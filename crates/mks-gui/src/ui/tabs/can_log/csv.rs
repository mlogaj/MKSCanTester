//! CSV export of the log (RFC 4180, CRLF line endings).

use std::borrow::Cow;
use std::io::{self, Write};

use super::buffer::LogEntry;
use super::hex::format_id;

/// Header line (without line ending).
pub const HEADER: &str = "time_ms,dir,id,dlc,data_hex,crc_ok,description";

/// One CSV record (without line ending).
pub fn record(e: &LogEntry) -> String {
    format!(
        "{:.3},{},{},{},{},{},{}",
        e.time_ms,
        e.dir.label(),
        format_id(e.frame.id()),
        e.frame.len(),
        escape(&e.data_hex),
        e.crc_ok,
        escape(&e.description),
    )
}

/// Writes the header and one record per entry; returns the number of records.
pub fn write_csv<'a, W: Write>(
    mut out: W,
    entries: impl IntoIterator<Item = &'a LogEntry>,
) -> io::Result<usize> {
    write!(out, "{HEADER}\r\n")?;
    let mut count = 0;
    for e in entries {
        write!(out, "{}\r\n", record(e))?;
        count += 1;
    }
    out.flush()?;
    Ok(count)
}

/// Quotes a field if it contains a separator, quote or line break.
fn escape(field: &str) -> Cow<'_, str> {
    if field.contains([',', '"', '\n', '\r']) {
        Cow::Owned(format!("\"{}\"", field.replace('"', "\"\"")))
    } else {
        Cow::Borrowed(field)
    }
}

#[cfg(test)]
mod tests {
    use mks_protocol::Frame;

    use super::super::buffer::Dir;
    use super::*;

    #[test]
    fn escapes_fields() {
        assert_eq!(escape("enable motor"), "enable motor");
        assert_eq!(escape("a, b"), "\"a, b\"");
        assert_eq!(escape("say \"hi\""), "\"say \"\"hi\"\"\"");
        assert_eq!(escape("line\nbreak"), "\"line\nbreak\"");
    }

    #[test]
    fn formats_records() {
        let e = LogEntry::new(
            0,
            1234.5678,
            Dir::Tx,
            Frame::with_crc(1, &[0xF3, 0x01]).expect("frame"),
        );
        assert_eq!(record(&e), "1234.568,TX,0x001,3,F3 01 F5,true,enable motor");

        let e = LogEntry::new(
            1,
            0.0,
            Dir::Rx,
            Frame::new(0x7FF, &[0x82, 0x05, 0x00]).expect("frame"),
        );
        let r = record(&e);
        assert!(r.starts_with("0.000,RX,0x7FF,3,82 05 00,false,"), "{r}");
    }

    #[test]
    fn description_with_comma_is_quoted() {
        let frame = Frame::with_crc(1, &[0xFD, 0x01, 0x40, 0x02, 0x00, 0xFA, 0x00]).expect("frame");
        let e = LogEntry::new(0, 0.0, Dir::Tx, frame);
        assert!(e.description.contains(','), "{}", e.description);
        let r = record(&e);
        assert!(r.ends_with(&format!("\"{}\"", e.description)), "{r}");
    }

    #[test]
    fn writes_header_and_records() {
        let entries = [
            LogEntry::new(
                0,
                1.0,
                Dir::Tx,
                Frame::with_crc(1, &[0xF3, 0x01]).expect("f"),
            ),
            LogEntry::new(
                1,
                2.0,
                Dir::Rx,
                Frame::with_crc(1, &[0xF3, 0x01]).expect("f"),
            ),
        ];
        let mut out = Vec::new();
        assert_eq!(write_csv(&mut out, &entries).expect("write"), 2);
        let text = String::from_utf8(out).expect("utf8");
        let lines: Vec<_> = text.split("\r\n").collect();
        assert_eq!(lines.len(), 4);
        assert_eq!(lines[0], HEADER);
        assert!(lines[1].starts_with("1.000,TX,"));
        assert!(lines[2].starts_with("2.000,RX,"));
        assert_eq!(lines[3], "");
    }
}
