//! Device descriptors: the firmware's exported table description
//! (`descriptors/<model>/<major>.<minor>.json`, format 2) mapping register
//! names to addresses, widths, access and value kinds. This module parses
//! descriptors, selects one for a servo and codes values. The caller
//! supplies the JSON text. [`crate::abi`] ships the descriptors of the
//! layouts it knows: [`abi::descriptors::CURRENT`](crate::abi::descriptors::CURRENT)
//! for its own layout and [`abi::descriptors::ALL`](crate::abi::descriptors::ALL)
//! for every one. A program can also load the file for the model and version
//! the servo reports.

use std::fmt;

use serde::Deserialize;
use serde::de::Error as _;

use osc_servo_abi::version::unpack_version;

/// The descriptor format this crate reads.
pub const FORMAT: u8 = osc_servo_abi::descriptors::FORMAT as u8;
const _: () = assert!(osc_servo_abi::descriptors::FORMAT <= u8::MAX as u32);

/// The control table of one model and firmware layout version, field by
/// field.
#[derive(Debug, Clone, Deserialize)]
#[non_exhaustive]
pub struct Descriptor {
    /// The descriptor format, [`FORMAT`] for this crate.
    pub format: u8,
    /// The model name.
    pub model: String,
    /// The model number a PING or an identity read reports.
    pub model_number: u16,
    /// The firmware major version of the layout.
    pub firmware_major: u8,
    /// The firmware minor version of the layout.
    pub firmware_minor: u8,
    /// The table size in bytes. Every field ends within it.
    pub table_size: u16,
    /// The fields, in the descriptor's order.
    pub fields: Vec<Field>,
}

/// One field of the control table.
#[derive(Debug, Clone, Deserialize)]
#[non_exhaustive]
pub struct Field {
    /// The field name.
    pub name: String,
    /// The address of the first byte.
    pub addr: u16,
    /// The width in bytes.
    pub width: u16,
    /// Whether a host may write it.
    pub access: Access,
    /// How its bytes code the value.
    pub kind: Kind,
    /// The lowest value the servo takes, when the descriptor states one.
    #[serde(default)]
    pub min: Option<i64>,
    /// The highest value the servo takes, when the descriptor states one.
    #[serde(default)]
    pub max: Option<i64>,
    /// The named values of an `Enum` field.
    #[serde(default)]
    pub variants: Vec<Variant>,
}

/// Whether a host may write a field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum Access {
    /// Read-only.
    Ro,
    /// Read and write.
    Rw,
}

impl Access {
    /// The descriptor's spelling: `ro` or `rw`.
    pub fn as_str(self) -> &'static str {
        match self {
            Access::Ro => "ro",
            Access::Rw => "rw",
        }
    }
}

/// How a field's bytes code its value.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "lowercase")]
#[non_exhaustive]
pub enum Kind {
    /// An unsigned little-endian integer of 1, 2 or 4 bytes.
    Uint,
    /// A signed little-endian integer of 1, 2 or 4 bytes.
    Int,
    /// One byte, nonzero for true.
    Bool,
    /// An unsigned little-endian code of 1, 2 or 4 bytes that `variants`
    /// names. In every width the code is 0 to 255, the range of
    /// [`Variant::value`] and [`Value::Enum`].
    Enum,
    /// Raw bytes.
    Bytes,
}

/// One named value of an `Enum` field.
#[derive(Debug, Clone, Deserialize)]
pub struct Variant {
    /// The name.
    pub name: String,
    /// The code the field holds for this name, 0 to 255.
    pub value: u8,
}

/// Why [`Descriptor::parse`] refused a descriptor.
#[derive(Debug)]
#[non_exhaustive]
pub enum ParseError {
    /// The JSON does not parse, or a field breaks a rule of
    /// [`Descriptor::parse`]. The text names the field.
    Json(serde_json::Error),
    /// The descriptor has this format, not [`FORMAT`].
    Format(u8),
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParseError::Json(e) => write!(f, "{e}"),
            ParseError::Format(v) => write!(f, "descriptor format {v}, want {FORMAT}"),
        }
    }
}

impl std::error::Error for ParseError {}

impl Descriptor {
    /// Parses a descriptor from its JSON text. Refuses a format other than
    /// [`FORMAT`], a field width its kind cannot code and a field that ends
    /// past `table_size`.
    pub fn parse(json: &str) -> Result<Self, ParseError> {
        let d: Descriptor = serde_json::from_str(json).map_err(ParseError::Json)?;
        if d.format != FORMAT {
            return Err(ParseError::Format(d.format));
        }
        for f in &d.fields {
            let codes = match f.kind {
                Kind::Uint | Kind::Int | Kind::Enum => matches!(f.width, 1 | 2 | 4),
                Kind::Bool => f.width == 1,
                Kind::Bytes => f.width > 0,
            };
            let msg = if !codes {
                format!("field {}: width {} for kind {:?}", f.name, f.width, f.kind)
            } else if f
                .addr
                .checked_add(f.width)
                .is_none_or(|end| end > d.table_size)
            {
                format!("field {}: ends past table_size {}", f.name, d.table_size)
            } else {
                continue;
            };
            return Err(ParseError::Json(serde_json::Error::custom(msg)));
        }
        Ok(d)
    }

    /// The field named `name`.
    pub fn field(&self, name: &str) -> Option<&Field> {
        self.fields.iter().find(|f| f.name == name)
    }
}

impl Field {
    /// The address one past the field's last byte.
    pub fn end(&self) -> u16 {
        self.addr + self.width
    }

    /// The variant of `value`, when the field names one.
    pub fn variant(&self, value: u8) -> Option<&Variant> {
        self.variants.iter().find(|v| v.value == value)
    }
}

/// A set of descriptors, at most one per model and major.minor layout.
/// Several minors of one model can be held, so that [`Self::select`] can
/// pick the newest that the servo's version allows.
#[derive(Debug, Default)]
pub struct Registry {
    descriptors: Vec<Descriptor>,
}

/// The descriptor [`Registry::select`] picked for a servo, or why there is
/// none.
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub enum Selection<'a> {
    /// The descriptor of the servo's exact major.minor.
    Exact(&'a Descriptor),
    /// The same major and an older minor. It is a valid subset of the
    /// servo's table.
    OlderMinor(&'a Descriptor),
    /// The model is known, but no descriptor is at or below the servo's
    /// major.minor. The major differs, or every known minor is newer.
    Incompatible {
        /// The highest major.minor known for the model.
        newest: (u8, u8),
    },
    /// No descriptor of the servo's model.
    UnknownModel,
}

impl Registry {
    /// An empty registry.
    pub fn new() -> Self {
        Self::default()
    }

    /// Adds a descriptor, and replaces one with the same model number and
    /// major.minor.
    pub fn push(&mut self, d: Descriptor) {
        self.descriptors.retain(|e| {
            (e.model_number, e.firmware_major, e.firmware_minor)
                != (d.model_number, d.firmware_major, d.firmware_minor)
        });
        self.descriptors.push(d);
    }

    /// The descriptors held.
    pub fn iter(&self) -> impl Iterator<Item = &Descriptor> {
        self.descriptors.iter()
    }

    /// Picks the descriptor for the model and packed firmware version a
    /// servo reports. It picks the same major and the largest known minor at
    /// or below the servo's. While the major is 0, only the servo's exact minor
    /// matches, since a 0.x table promises no compatibility. The patch
    /// version does not change the layout.
    pub fn select(&self, model: u16, fw: u16) -> Selection<'_> {
        let (major, minor, _) = unpack_version(fw);
        let mut known = self.descriptors.iter().filter(|d| d.model_number == model);
        let Some(first) = known.next() else {
            return Selection::UnknownModel;
        };
        let mut newest = first;
        let mut best: Option<&Descriptor> = None;
        for d in std::iter::once(first).chain(known) {
            if (d.firmware_major, d.firmware_minor) > (newest.firmware_major, newest.firmware_minor)
            {
                newest = d;
            }
            if d.firmware_major == major
                && (d.firmware_minor == minor || (major != 0 && d.firmware_minor < minor))
                && best.is_none_or(|b| d.firmware_minor > b.firmware_minor)
            {
                best = Some(d);
            }
        }
        match best {
            Some(d) if d.firmware_minor == minor => Selection::Exact(d),
            Some(d) => Selection::OlderMinor(d),
            None => Selection::Incompatible {
                newest: (newest.firmware_major, newest.firmware_minor),
            },
        }
    }
}

/// A register value. The variant follows the field's [`Kind`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Value {
    /// The value of a `Uint` field.
    Uint(u64),
    /// The value of an `Int` field.
    Int(i64),
    /// The value of a `Bool` field.
    Bool(bool),
    /// The code of an `Enum` field, which [`Field::variant`] names.
    Enum(u8),
    /// The bytes of a `Bytes` field.
    Bytes(Vec<u8>),
}

/// Why [`decode`] or [`encode`] refused a value.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum CodecError {
    /// The field is read-only.
    ReadOnly,
    /// The value's variant is not the field's kind.
    Kind,
    /// A scalar width other than 1, 2 or 4.
    Width(u16),
    /// The byte count does not fit the field.
    Length {
        /// The field's width.
        want: u16,
        /// The bytes given.
        got: usize,
    },
    /// The value does not fit the field's width.
    Overflow,
}

impl fmt::Display for CodecError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            CodecError::ReadOnly => write!(f, "read-only"),
            CodecError::Kind => write!(f, "value does not match the field kind"),
            CodecError::Width(w) => write!(f, "unsupported scalar width {w}"),
            CodecError::Length { want, got } => write!(f, "wants {want} B, got {got}"),
            CodecError::Overflow => write!(f, "value overflows the field"),
        }
    }
}

impl std::error::Error for CodecError {}

/// Decodes the bytes of `field` as its kind codes them. A scalar takes the
/// first `width` bytes and refuses fewer. A `Bool` reads the first byte
/// only, and no byte reads `false`. An `Enum` code past 255 is
/// [`CodecError::Overflow`]. A `Bytes` field takes every byte given,
/// whatever its width.
pub fn decode(field: &Field, bytes: &[u8]) -> Result<Value, CodecError> {
    Ok(match field.kind {
        Kind::Uint => Value::Uint(scalar_le(field, bytes)?),
        Kind::Int => {
            let raw = scalar_le(field, bytes)?;
            Value::Int(match field.width {
                1 => raw as u8 as i8 as i64,
                2 => raw as u16 as i16 as i64,
                _ => raw as u32 as i32 as i64,
            })
        }
        Kind::Bool => Value::Bool(bytes.first().copied().unwrap_or(0) != 0),
        // Unsigned: a discriminant past 127 must not sign-extend.
        Kind::Enum => {
            Value::Enum(u8::try_from(scalar_le(field, bytes)?).map_err(|_| CodecError::Overflow)?)
        }
        Kind::Bytes => Value::Bytes(bytes.to_vec()),
    })
}

/// Encodes `value` into the `width` bytes of `field`. It checks the access,
/// the kind and that the value fits the width. It does not check `min` and
/// `max`. The servo checks the value and refuses it with its own result
/// code.
pub fn encode(field: &Field, value: &Value) -> Result<Vec<u8>, CodecError> {
    if field.access == Access::Ro {
        return Err(CodecError::ReadOnly);
    }
    match (field.kind, value) {
        (Kind::Uint, Value::Uint(v)) => write_uint(field, *v),
        (Kind::Int, Value::Int(v)) => {
            let (lo, hi) = match field.width {
                1 => (i8::MIN as i64, i8::MAX as i64),
                2 => (i16::MIN as i64, i16::MAX as i64),
                4 => (i32::MIN as i64, i32::MAX as i64),
                w => return Err(CodecError::Width(w)),
            };
            if *v < lo || *v > hi {
                return Err(CodecError::Overflow);
            }
            Ok(v.to_le_bytes()[..field.width as usize].to_vec())
        }
        (Kind::Bool, Value::Bool(on)) => Ok(vec![*on as u8]),
        (Kind::Enum, Value::Enum(v)) => write_uint(field, *v as u64),
        (Kind::Bytes, Value::Bytes(b)) => {
            if b.len() != field.width as usize {
                return Err(CodecError::Length {
                    want: field.width,
                    got: b.len(),
                });
            }
            Ok(b.clone())
        }
        _ => Err(CodecError::Kind),
    }
}

/// Little-endian unsigned scalar of the field's width.
fn scalar_le(field: &Field, bytes: &[u8]) -> Result<u64, CodecError> {
    let w = field.width as usize;
    if !matches!(w, 1 | 2 | 4) {
        return Err(CodecError::Width(field.width));
    }
    if bytes.len() < w {
        return Err(CodecError::Length {
            want: field.width,
            got: bytes.len(),
        });
    }
    Ok(bytes[..w]
        .iter()
        .enumerate()
        .fold(0u64, |v, (i, &b)| v | ((b as u64) << (8 * i))))
}

fn write_uint(field: &Field, v: u64) -> Result<Vec<u8>, CodecError> {
    let max = match field.width {
        1 => u8::MAX as u64,
        2 => u16::MAX as u64,
        4 => u32::MAX as u64,
        w => return Err(CodecError::Width(w)),
    };
    if v > max {
        return Err(CodecError::Overflow);
    }
    Ok(v.to_le_bytes()[..field.width as usize].to_vec())
}

#[cfg(test)]
mod tests {
    use super::*;
    use osc_servo_abi::version::pack_version;

    const MINIMAL: &str = r#"{
        "format": 2, "model": "osc-servo", "class": "servo", "model_number": 257,
        "firmware_major": 0, "firmware_minor": 1, "table_size": 1024,
        "generator": "test",
        "fields": [
            {"name": "id", "addr": 16, "width": 1, "access": "rw", "kind": "uint", "min": 1, "max": 249},
            {"name": "goal_position", "addr": 388, "width": 4, "access": "rw", "kind": "int"},
            {"name": "torque_enable", "addr": 384, "width": 1, "access": "rw", "kind": "bool"},
            {"name": "mode", "addr": 385, "width": 1, "access": "rw", "kind": "enum",
             "variants": [{"name": "OpenLoop", "value": 0}, {"name": "Position", "value": 3}]},
            {"name": "profile_words", "addr": 512, "width": 4, "access": "rw", "kind": "bytes"},
            {"name": "pos", "addr": 600, "width": 2, "access": "ro", "kind": "uint"}
        ]
    }"#;

    fn minimal() -> Descriptor {
        Descriptor::parse(MINIMAL).unwrap()
    }

    fn at(model: u16, major: u8, minor: u8) -> Descriptor {
        let mut d = minimal();
        d.model_number = model;
        d.firmware_major = major;
        d.firmware_minor = minor;
        d
    }

    fn version(d: &Descriptor) -> (u8, u8) {
        (d.firmware_major, d.firmware_minor)
    }

    #[test]
    fn parses_format_2() {
        let d = minimal();
        assert_eq!(d.model_number, 257);
        assert_eq!((d.firmware_major, d.firmware_minor), (0, 1));
        let id = d.field("id").unwrap();
        assert_eq!((id.addr, id.width, id.end()), (16, 1, 17));
        assert_eq!((id.min, id.max), (Some(1), Some(249)));
        assert_eq!(id.access, Access::Rw);
        assert!(d.field("goal_pos").is_none());
        assert_eq!(
            d.field("mode").unwrap().variant(3).unwrap().name,
            "Position"
        );
    }

    #[test]
    fn rejects_other_formats() {
        let json = MINIMAL.replacen("\"format\": 2", "\"format\": 1", 1);
        assert!(matches!(
            Descriptor::parse(&json),
            Err(ParseError::Format(1))
        ));
        assert!(matches!(Descriptor::parse("{"), Err(ParseError::Json(_))));
    }

    fn one_field(
        table_size: u16,
        addr: u16,
        width: u16,
        kind: &str,
    ) -> Result<Descriptor, ParseError> {
        Descriptor::parse(&format!(
            r#"{{"format": 2, "model": "x", "model_number": 1, "firmware_major": 0,
                "firmware_minor": 1, "table_size": {table_size}, "fields": [{{"name": "f",
                "addr": {addr}, "width": {width}, "access": "rw", "kind": "{kind}"}}]}}"#
        ))
    }

    #[test]
    fn a_field_past_the_table_is_a_parse_error() {
        assert!(matches!(
            one_field(0, 65535, 2, "uint"),
            Err(ParseError::Json(_))
        ));
        assert!(matches!(
            one_field(1024, 1023, 2, "uint"),
            Err(ParseError::Json(_))
        ));
        assert!(matches!(
            one_field(65535, 65535, 1, "bool"),
            Err(ParseError::Json(_))
        ));
        let d = one_field(1024, 1022, 2, "uint").unwrap();
        assert_eq!(d.field("f").unwrap().end(), 1024);
    }

    #[test]
    fn a_width_its_kind_cannot_code_is_a_parse_error() {
        for (kind, width) in [
            ("uint", 3),
            ("int", 8),
            ("enum", 0),
            ("bool", 2),
            ("bytes", 0),
        ] {
            assert!(
                matches!(one_field(1024, 0, width, kind), Err(ParseError::Json(_))),
                "{kind} {width}"
            );
        }
        for (kind, width) in [
            ("uint", 4),
            ("int", 2),
            ("enum", 1),
            ("bool", 1),
            ("bytes", 240),
        ] {
            assert!(one_field(1024, 0, width, kind).is_ok(), "{kind} {width}");
        }
    }

    #[test]
    fn every_shipped_descriptor_parses() {
        for json in osc_servo_abi::descriptors::ALL {
            Descriptor::parse(json).unwrap();
        }
    }

    #[test]
    fn push_replaces_same_layout_only() {
        let mut reg = Registry::new();
        reg.push(at(257, 0, 1));
        reg.push(at(257, 0, 1));
        reg.push(at(257, 0, 2));
        reg.push(at(258, 0, 1));
        assert_eq!(reg.iter().count(), 3);
    }

    #[test]
    fn selection_matrix() {
        let mut reg = Registry::new();
        reg.push(at(257, 1, 0));
        reg.push(at(257, 1, 2));
        reg.push(at(257, 2, 0));
        let sel = |major, minor| reg.select(257, pack_version(major, minor, 9));

        assert!(matches!(sel(1, 2), Selection::Exact(d) if version(d) == (1, 2)));
        assert!(matches!(sel(1, 5), Selection::OlderMinor(d) if version(d) == (1, 2)));
        assert!(matches!(sel(1, 1), Selection::OlderMinor(d) if version(d) == (1, 0)));
        assert!(matches!(sel(2, 0), Selection::Exact(d) if version(d) == (2, 0)));
        assert!(matches!(
            sel(3, 0),
            Selection::Incompatible { newest: (2, 0) }
        ));
        assert!(matches!(
            reg.select(0x0999, pack_version(1, 2, 0)),
            Selection::UnknownModel
        ));
    }

    /// While the major is 0 a minor is a whole layout: a 0.1 servo gets no
    /// 0.2 descriptor and a 0.2 servo no 0.1 one.
    #[test]
    fn a_0_1_servo_gets_no_0_2_descriptor() {
        let mut reg = Registry::new();
        reg.push(at(257, 0, 2));
        assert!(matches!(
            reg.select(257, pack_version(0, 1, 2)),
            Selection::Incompatible { newest: (0, 2) }
        ));
        assert!(matches!(
            reg.select(257, pack_version(0, 3, 0)),
            Selection::Incompatible { newest: (0, 2) }
        ));
        reg.push(at(257, 0, 1));
        assert!(matches!(
            reg.select(257, pack_version(0, 2, 0)),
            Selection::Exact(d) if version(d) == (0, 2)
        ));
        assert!(matches!(
            reg.select(257, pack_version(0, 1, 2)),
            Selection::Exact(d) if version(d) == (0, 1)
        ));
    }

    #[test]
    fn newer_minors_only_is_incompatible() {
        let mut reg = Registry::new();
        reg.push(at(257, 1, 3));
        assert!(matches!(
            reg.select(257, pack_version(1, 1, 0)),
            Selection::Incompatible { newest: (1, 3) }
        ));
    }

    #[test]
    fn uint_round_trips() {
        let d = minimal();
        let f = d.field("pos").unwrap();
        assert_eq!(decode(f, &[0xE8, 0x03]).unwrap(), Value::Uint(1000));
        let f = d.field("id").unwrap();
        assert_eq!(encode(f, &Value::Uint(7)).unwrap(), vec![7]);
        assert_eq!(encode(f, &Value::Uint(256)), Err(CodecError::Overflow));
        assert_eq!(encode(f, &Value::Int(7)), Err(CodecError::Kind));
    }

    #[test]
    fn int_round_trips_and_signs() {
        let d = minimal();
        let f = d.field("goal_position").unwrap();
        let bytes = encode(f, &Value::Int(-100000)).unwrap();
        assert_eq!(bytes, (-100000i32).to_le_bytes());
        assert_eq!(decode(f, &bytes).unwrap(), Value::Int(-100000));
        assert_eq!(encode(f, &Value::Int(1 << 40)), Err(CodecError::Overflow));
    }

    #[test]
    fn bool_round_trips() {
        let d = minimal();
        let f = d.field("torque_enable").unwrap();
        assert_eq!(encode(f, &Value::Bool(true)).unwrap(), vec![1]);
        assert_eq!(decode(f, &[0]).unwrap(), Value::Bool(false));
    }

    #[test]
    fn enum_round_trips_unsigned() {
        let d = minimal();
        let f = d.field("mode").unwrap();
        assert_eq!(encode(f, &Value::Enum(200)).unwrap(), vec![200]);
        assert_eq!(decode(f, &[200]).unwrap(), Value::Enum(200));
    }

    #[test]
    fn bytes_round_trips_exact_length() {
        let d = minimal();
        let f = d.field("profile_words").unwrap();
        let v = Value::Bytes(vec![0xaa, 0xbb, 0, 0]);
        assert_eq!(encode(f, &v).unwrap(), vec![0xaa, 0xbb, 0, 0]);
        assert_eq!(decode(f, &[0xaa, 0xbb, 0, 0]).unwrap(), v);
        assert_eq!(
            encode(f, &Value::Bytes(vec![0xaa])),
            Err(CodecError::Length { want: 4, got: 1 })
        );
    }

    #[test]
    fn ro_and_short_reads_reject() {
        let d = minimal();
        let f = d.field("pos").unwrap();
        assert_eq!(encode(f, &Value::Uint(0)), Err(CodecError::ReadOnly));
        assert_eq!(decode(f, &[1]), Err(CodecError::Length { want: 2, got: 1 }));
    }
}
