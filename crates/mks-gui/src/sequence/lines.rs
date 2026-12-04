//! Line numbers of YAML nodes, for semantic error messages.
//!
//! serde reports locations only for errors raised while deserializing. Checks that need
//! the application context (soft speed limit, microstep, …) run afterwards, so the
//! source is scanned a second time with an event parser and the line of every node is
//! recorded under its path (`steps[3].loop.steps[0]` → line 12).

use std::collections::HashMap;

use saphyr_parser::{Event, Parser};

/// One element of a node path.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub enum Seg {
    /// Value of a mapping key.
    Key(String),
    /// Item of a sequence.
    Index(usize),
}

/// Lines (1-based) of the nodes of a YAML document by path.
#[derive(Debug, Clone, Default)]
pub struct LineMap {
    lines: HashMap<Vec<Seg>, usize>,
}

enum Container {
    Seq { path: Vec<Seg>, next: usize },
    Map { path: Vec<Seg>, key: Option<String> },
}

impl LineMap {
    /// Scans `source`. Returns an empty map if it is not valid YAML (serde reports that).
    pub fn scan(source: &str) -> Self {
        let mut map = Self::default();
        let mut stack: Vec<Container> = Vec::new();
        for item in Parser::new_from_str(source) {
            let Ok((event, span)) = item else {
                break;
            };
            let line = span.start.line();
            match event {
                Event::Scalar(value, ..) => {
                    if let Some(path) = node_path(&mut stack, Some(&value)) {
                        map.lines.entry(path).or_insert(line);
                    }
                }
                Event::Alias(_) => {
                    if let Some(path) = node_path(&mut stack, None) {
                        map.lines.entry(path).or_insert(line);
                    }
                }
                Event::SequenceStart(..) => {
                    let path = node_path(&mut stack, None).unwrap_or_default();
                    map.lines.entry(path.clone()).or_insert(line);
                    stack.push(Container::Seq { path, next: 0 });
                }
                Event::MappingStart(..) => {
                    let path = node_path(&mut stack, None).unwrap_or_default();
                    map.lines.entry(path.clone()).or_insert(line);
                    stack.push(Container::Map { path, key: None });
                }
                Event::SequenceEnd | Event::MappingEnd => {
                    stack.pop();
                }
                Event::DocumentEnd => break,
                _ => {}
            }
        }
        map
    }

    /// Line of the node at `path`, or of its closest ancestor that has one.
    pub fn line(&self, path: &[Seg]) -> Option<usize> {
        (1..=path.len())
            .rev()
            .find_map(|n| self.lines.get(&path[..n]).copied())
    }
}

/// Path of the node that starts now, `None` if it is a mapping key (a scalar key is
/// remembered as the key of the following value).
fn node_path(stack: &mut [Container], scalar: Option<&str>) -> Option<Vec<Seg>> {
    match stack.last_mut() {
        None => Some(Vec::new()),
        Some(Container::Seq { path, next }) => {
            let mut p = path.clone();
            p.push(Seg::Index(*next));
            *next += 1;
            Some(p)
        }
        Some(Container::Map { path, key }) => match key.take() {
            Some(k) => {
                let mut p = path.clone();
                p.push(Seg::Key(k));
                Some(p)
            }
            None => {
                // A key. Complex (non-scalar) keys get a placeholder name.
                *key = Some(scalar.unwrap_or("?").to_owned());
                if scalar.is_some() {
                    None
                } else {
                    let mut p = path.clone();
                    p.push(Seg::Key("?".into()));
                    Some(p)
                }
            }
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(k: &str) -> Seg {
        Seg::Key(k.into())
    }

    #[test]
    fn records_lines_of_nested_nodes() {
        let src = "name: x\nsteps:\n  - enable\n  - loop:\n      count: 2\n      steps:\n        - wait: 5\n        - move_rel: { distance: 3 }\n";
        let m = LineMap::scan(src);
        assert_eq!(m.line(&[key("name")]), Some(1));
        assert_eq!(m.line(&[key("steps"), Seg::Index(0)]), Some(3));
        assert_eq!(m.line(&[key("steps"), Seg::Index(1)]), Some(4));
        let inner = [
            key("steps"),
            Seg::Index(1),
            key("loop"),
            key("steps"),
            Seg::Index(1),
        ];
        assert_eq!(m.line(&inner), Some(8));
        let mut field = inner.to_vec();
        field.extend([key("move_rel"), key("distance")]);
        assert_eq!(m.line(&field), Some(8));
        // Unknown paths fall back to the closest ancestor.
        let mut missing = inner.to_vec();
        missing.push(key("nope"));
        assert_eq!(m.line(&missing), Some(8));
        assert_eq!(m.line(&[key("count")]), None);
    }

    #[test]
    fn invalid_yaml_gives_partial_map() {
        let m = LineMap::scan("a: [1, 2\n");
        assert_eq!(m.line(&[key("b")]), None);
    }
}
