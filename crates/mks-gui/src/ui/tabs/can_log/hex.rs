//! Tolerant parsing of user input (hex bytes, CAN IDs) and hex formatting.

use std::fmt::Write as _;

use mks_protocol::MAX_STANDARD_ID;

/// Parses hex bytes typed by the user.
///
/// Accepted: `F3 01`, `F3,01`, `0xF3, 0x01`, `F301`, `f3:01`, `5` (single digit = one
/// byte). Tokens are separated by whitespace, `,`, `;`, `:` or `-`; each token may carry a
/// `0x` prefix and contains one or more whole bytes (an even number of hex digits, or a
/// single digit).
pub fn parse_hex_bytes(input: &str) -> Result<Vec<u8>, String> {
    let mut bytes = Vec::new();
    for token in input
        .split(|c: char| c.is_whitespace() || matches!(c, ',' | ';' | ':' | '-'))
        .filter(|t| !t.is_empty())
    {
        let digits = strip_hex_prefix(token).unwrap_or(token);
        if digits.is_empty() {
            return Err(format!("'{token}' has no hex digits"));
        }
        if let Some(bad) = digits.chars().find(|c| !c.is_ascii_hexdigit()) {
            return Err(format!("'{bad}' in '{token}' is not a hex digit"));
        }
        if digits.len() == 1 {
            bytes.push(hex_digit(digits.as_bytes()[0]));
            continue;
        }
        if !digits.len().is_multiple_of(2) {
            return Err(format!(
                "'{token}' has an odd number of hex digits; separate the bytes"
            ));
        }
        for pair in digits.as_bytes().as_chunks::<2>().0 {
            bytes.push(hex_digit(pair[0]) << 4 | hex_digit(pair[1]));
        }
    }
    Ok(bytes)
}

/// Parses a CAN ID: decimal (`26`), `0x1A` or `1Ah` (hex). Range `0..=0x7FF`.
pub fn parse_can_id(input: &str) -> Result<u16, String> {
    let s = input.trim();
    if s.is_empty() {
        return Err("enter a CAN ID".into());
    }
    let (digits, radix) = if let Some(hex) = strip_hex_prefix(s) {
        (hex, 16)
    } else if let Some(hex) = s.strip_suffix(['h', 'H']) {
        (hex, 16)
    } else {
        (s, 10)
    };
    let value = u32::from_str_radix(digits, radix).map_err(|_| {
        if radix == 16 {
            format!("'{s}' is not a hex number")
        } else {
            format!("'{s}' is not a number (use 0x.. for hex)")
        }
    })?;
    u16::try_from(value)
        .ok()
        .filter(|&id| id <= MAX_STANDARD_ID)
        .ok_or_else(|| format!("CAN ID {value:#X} exceeds {MAX_STANDARD_ID:#X}"))
}

/// Formats bytes as upper-case hex separated by spaces, e.g. `F3 01 F5`.
pub fn format_hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 3);
    for (i, b) in bytes.iter().enumerate() {
        if i > 0 {
            s.push(' ');
        }
        // Writing to a String cannot fail.
        let _ = write!(s, "{b:02X}");
    }
    s
}

/// Formats a CAN ID as `0x001`.
pub fn format_id(id: u16) -> String {
    format!("0x{id:03X}")
}

fn strip_hex_prefix(s: &str) -> Option<&str> {
    s.strip_prefix("0x").or_else(|| s.strip_prefix("0X"))
}

/// Value of an ASCII hex digit (caller checked `is_ascii_hexdigit`).
fn hex_digit(c: u8) -> u8 {
    // A hex digit value is below 16, so the cast is lossless.
    char::from(c).to_digit(16).unwrap_or(0) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_common_hex_notations() {
        let expected = vec![0xF3, 0x01, 0xF5];
        for input in [
            "F3 01 F5",
            "f3 01 f5",
            "F3,01,F5",
            "0xF3, 0x01, 0xF5",
            "0XF3 0x01 0xf5",
            "F301F5",
            "  F3   01\tF5  ",
            "F3:01:F5",
            "F3-01-F5",
            "F3; 01; F5",
            "F301 F5",
        ] {
            assert_eq!(parse_hex_bytes(input), Ok(expected.clone()), "{input}");
        }
    }

    #[test]
    fn single_digits_are_bytes() {
        assert_eq!(parse_hex_bytes("F3 1"), Ok(vec![0xF3, 0x01]));
        assert_eq!(parse_hex_bytes("0x5"), Ok(vec![0x05]));
    }

    #[test]
    fn empty_input_is_no_bytes() {
        assert_eq!(parse_hex_bytes(""), Ok(vec![]));
        assert_eq!(parse_hex_bytes(" , "), Ok(vec![]));
    }

    #[test]
    fn rejects_invalid_hex() {
        assert!(parse_hex_bytes("F3 0G").is_err());
        assert!(parse_hex_bytes("F30").is_err());
        assert!(parse_hex_bytes("0x").is_err());
        assert!(parse_hex_bytes("hello").is_err());
    }

    #[test]
    fn parses_can_ids() {
        assert_eq!(parse_can_id("1"), Ok(1));
        assert_eq!(parse_can_id(" 26 "), Ok(26));
        assert_eq!(parse_can_id("0x1A"), Ok(0x1A));
        assert_eq!(parse_can_id("0X7ff"), Ok(0x7FF));
        assert_eq!(parse_can_id("1Ah"), Ok(0x1A));
        assert_eq!(parse_can_id("0"), Ok(0));
        assert!(parse_can_id("").is_err());
        assert!(parse_can_id("0x800").is_err());
        assert!(parse_can_id("2048").is_err());
        assert!(parse_can_id("1A").is_err());
        assert!(parse_can_id("-1").is_err());
        assert!(parse_can_id("99999999999").is_err());
    }

    #[test]
    fn formats_hex() {
        assert_eq!(format_hex(&[]), "");
        assert_eq!(format_hex(&[0x0A, 0xFF, 0x00]), "0A FF 00");
        assert_eq!(format_id(1), "0x001");
        assert_eq!(format_id(0x7FF), "0x7FF");
    }

    #[test]
    fn format_and_parse_round_trip() {
        let bytes: Vec<u8> = (0..=255).collect();
        assert_eq!(parse_hex_bytes(&format_hex(&bytes)), Ok(bytes));
    }
}
