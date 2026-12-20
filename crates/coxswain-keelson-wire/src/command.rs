//! The command side of Keelson on the conn node (D-041): the calls and
//! stream samples a station sends, decoded in place without a heap, and the
//! replies, encoded as coxswain-keelson's prost types are (tests/parity.rs).
//!
//! Decoding follows proto3 as prost does: unknown fields are skipped, an
//! absent field is its default, the last of a repeated singular field wins,
//! and a string that is not UTF-8 makes the message malformed.

use crate::WallTime;
use crate::pb::{Overflow, Writer};

/// The bytes are not the message they should be.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Malformed;

/// One field's value, by wire type.
#[derive(Copy, Clone, Debug)]
enum Value<'a> {
    Varint(u64),
    Fixed64,
    Len(&'a [u8]),
    Fixed32(u32),
}

/// Reads a message's fields in order.
struct Reader<'a> {
    buf: &'a [u8],
}

impl<'a> Reader<'a> {
    fn new(buf: &'a [u8]) -> Self {
        Self { buf }
    }

    fn varint(&mut self) -> Result<u64, Malformed> {
        let mut v = 0u64;
        for i in 0..10 {
            let (&b, rest) = self.buf.split_first().ok_or(Malformed)?;
            self.buf = rest;
            v |= u64::from(b & 0x7f) << (7 * i);
            if b & 0x80 == 0 {
                return Ok(v);
            }
        }
        Err(Malformed)
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], Malformed> {
        if self.buf.len() < n {
            return Err(Malformed);
        }
        let (head, rest) = self.buf.split_at(n);
        self.buf = rest;
        Ok(head)
    }

    fn next(&mut self) -> Option<Result<(u32, Value<'a>), Malformed>> {
        if self.buf.is_empty() {
            return None;
        }
        Some(self.field())
    }

    fn field(&mut self) -> Result<(u32, Value<'a>), Malformed> {
        let tag = self.varint()?;
        let field = u32::try_from(tag >> 3).map_err(|_| Malformed)?;
        if field == 0 {
            return Err(Malformed);
        }
        let value = match tag & 7 {
            0 => Value::Varint(self.varint()?),
            1 => {
                self.take(8)?;
                Value::Fixed64
            }
            2 => {
                let n = usize::try_from(self.varint()?).map_err(|_| Malformed)?;
                Value::Len(self.take(n)?)
            }
            5 => Value::Fixed32(u32::from_le_bytes(
                self.take(4)?.try_into().map_err(|_| Malformed)?,
            )),
            _ => return Err(Malformed),
        };
        Ok((field, value))
    }
}

fn string(v: Value<'_>) -> Result<&str, Malformed> {
    match v {
        Value::Len(b) => core::str::from_utf8(b).map_err(|_| Malformed),
        _ => Err(Malformed),
    }
}

fn bytes(v: Value<'_>) -> Result<&[u8], Malformed> {
    match v {
        Value::Len(b) => Ok(b),
        _ => Err(Malformed),
    }
}

fn boolean(v: Value<'_>) -> Result<bool, Malformed> {
    match v {
        Value::Varint(n) => Ok(n != 0),
        _ => Err(Malformed),
    }
}

fn float(v: Value<'_>) -> Result<f32, Malformed> {
    match v {
        Value::Fixed32(n) => Ok(f32::from_bits(n)),
        _ => Err(Malformed),
    }
}

// ------------------------------------------------------------ requests

/// `vehicle_control.ControlAxis`, under its axis name.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct AxisWire<'a> {
    pub name: &'a str,
    pub entity_id: &'a str,
    pub subject: &'a str,
    pub source_id: &'a str,
    pub unipolar: bool,
    pub invert: bool,
}

/// The most axes a mapping may name. Two are known; a few more leaves
/// room to refuse an unknown one by name.
pub const MAX_AXES: usize = 4;

/// `vehicle_control.ControlAxisMapping`.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct MappingWire<'a> {
    axes: [AxisWire<'a>; MAX_AXES],
    len: usize,
    pub min_interval_s: f32,
    pub max_axis_age_s: f32,
}

impl<'a> MappingWire<'a> {
    pub fn axes(&self) -> &[AxisWire<'a>] {
        &self.axes[..self.len]
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// A map entry: the last one for a name wins, as in a protobuf map.
    /// Err with more than [`MAX_AXES`] names.
    pub fn put(&mut self, axis: AxisWire<'a>) -> Result<(), Malformed> {
        if let Some(same) = self.axes[..self.len]
            .iter_mut()
            .find(|a| a.name == axis.name)
        {
            *same = axis;
            return Ok(());
        }
        *self.axes.get_mut(self.len).ok_or(Malformed)? = axis;
        self.len += 1;
        Ok(())
    }
}

pub fn decode_mapping(buf: &[u8]) -> Result<MappingWire<'_>, Malformed> {
    let mut m = MappingWire::default();
    let mut r = Reader::new(buf);
    while let Some(f) = r.next() {
        match f? {
            (1, v) => m.put(axis_entry(bytes(v)?)?)?,
            (2, v) => m.min_interval_s = float(v)?,
            (3, v) => m.max_axis_age_s = float(v)?,
            _ => {}
        }
    }
    Ok(m)
}

/// A map entry: key 1, the axis name; value 2, the `ControlAxis`.
fn axis_entry(buf: &[u8]) -> Result<AxisWire<'_>, Malformed> {
    let mut axis = AxisWire::default();
    let mut r = Reader::new(buf);
    while let Some(f) = r.next() {
        match f? {
            (1, v) => axis.name = string(v)?,
            (2, v) => {
                let named = axis.name;
                axis = control_axis(bytes(v)?)?;
                axis.name = named;
            }
            _ => {}
        }
    }
    Ok(axis)
}

fn control_axis(buf: &[u8]) -> Result<AxisWire<'_>, Malformed> {
    let mut axis = AxisWire::default();
    let mut r = Reader::new(buf);
    while let Some(f) = r.next() {
        match f? {
            (1, v) => axis.entity_id = string(v)?,
            (2, v) => axis.subject = string(v)?,
            (3, v) => axis.source_id = string(v)?,
            (4, v) => axis.unipolar = boolean(v)?,
            (5, v) => axis.invert = boolean(v)?,
            _ => {}
        }
    }
    Ok(axis)
}

/// The six `control_ownership` procedures.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OwnershipProcedure {
    Request,
    Decline,
    Cancel,
    Release,
    AllowTakeover,
    Take,
}

impl OwnershipProcedure {
    pub fn parse(procedure: &str) -> Option<Self> {
        Some(match procedure {
            "request" => Self::Request,
            "decline" => Self::Decline,
            "cancel" => Self::Cancel,
            "release" => Self::Release,
            "allow_takeover" => Self::AllowTakeover,
            "take" => Self::Take,
            _ => return None,
        })
    }
}

/// Any `control_ownership` request: every one starts `request_id` 1,
/// `group` 2; the rest is filled in for the procedures that have it.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct OwnershipCall<'a> {
    pub request_id: &'a str,
    pub group: &'a str,
    /// Take and release: the caller handed to or taking for.
    pub to: &'a str,
    /// Decline and cancel: the request answered.
    pub pending_request_id: &'a str,
    /// Request and take.
    pub mapping: MappingWire<'a>,
}

pub fn decode_ownership(
    procedure: OwnershipProcedure,
    buf: &[u8],
) -> Result<OwnershipCall<'_>, Malformed> {
    use OwnershipProcedure as P;
    let mut c = OwnershipCall::default();
    let mut r = Reader::new(buf);
    while let Some(f) = r.next() {
        match (procedure, f?) {
            (_, (1, v)) => c.request_id = string(v)?,
            (_, (2, v)) => c.group = string(v)?,
            (P::Request, (3, v)) | (P::Take, (4, v)) => c.mapping = decode_mapping(bytes(v)?)?,
            (P::Take | P::Release, (3, v)) => c.to = string(v)?,
            (P::Decline | P::Cancel, (3, v)) => c.pending_request_id = string(v)?,
            // Request's timeout_s, the reasons, allow_takeover's flag: all
            // still checked for their wire type, as prost would.
            (P::Request, (4, v)) | (P::AllowTakeover, (3, v)) => {
                if !matches!(v, Value::Fixed32(_) | Value::Varint(_)) {
                    return Err(Malformed);
                }
            }
            (P::Take, (5, v)) | (P::Decline, (4, v)) => {
                string(v)?;
            }
            _ => {}
        }
    }
    Ok(c)
}

/// `vehicle_lifecycle.ArmRequest`: whether to arm.
pub fn decode_arm(buf: &[u8]) -> Result<bool, Malformed> {
    let mut arm = false;
    let mut r = Reader::new(buf);
    while let Some(f) = r.next() {
        if let (2, v) = f? {
            arm = boolean(v)?;
        }
    }
    Ok(arm)
}

/// A stream sample: the `TimestampedFloat` value sealed in a
/// `core.Envelope`.
pub fn open_float(envelope: &[u8]) -> Result<f32, Malformed> {
    let mut payload: &[u8] = &[];
    let mut r = Reader::new(envelope);
    while let Some(f) = r.next() {
        if let (2, v) = f? {
            payload = bytes(v)?;
        }
    }
    let mut value = 0.0;
    let mut r = Reader::new(payload);
    while let Some(f) = r.next() {
        if let (2, v) = f? {
            value = float(v)?;
        }
    }
    Ok(value)
}

/// The `caller` in a query's attachment, a zenoh-ext serialized
/// `HashMap<String, String>`: a LEB128 count, then each key and value as a
/// LEB128 length and UTF-8 bytes. `None` if it is not there or the
/// attachment does not decode, which is no attachment (Keelson §3.8).
pub fn attachment_caller(attachment: &[u8]) -> Option<&str> {
    let mut r = Reader::new(attachment);
    let entries = r.varint().ok()?;
    let mut caller = None;
    for _ in 0..entries {
        let key = leb_string(&mut r)?;
        let value = leb_string(&mut r)?;
        if key == "caller" {
            caller = Some(value);
        }
    }
    r.buf.is_empty().then_some(caller).flatten()
}

fn leb_string<'a>(r: &mut Reader<'a>) -> Option<&'a str> {
    let n = usize::try_from(r.varint().ok()?).ok()?;
    core::str::from_utf8(r.take(n).ok()?).ok()
}

// ------------------------------------------------------------- replies

/// `interfaces.ErrorResponse`: a refusal.
pub fn error_response(w: &mut Writer<'_>, code: i32, description: &str) -> Result<(), Overflow> {
    w.string(1, description)?;
    w.enumeration(2, code)
}

/// `vehicle_lifecycle.ArmResponse`.
pub fn arm_response(w: &mut Writer<'_>, result: i32, detail: &str) -> Result<(), Overflow> {
    w.enumeration(1, result)?;
    w.string(3, detail)
}

/// `vehicle_control.ControlAxisMapping`, as given back by
/// `get_control_mapping`.
pub fn control_axis_mapping(w: &mut Writer<'_>, m: &MappingWire<'_>) -> Result<(), Overflow> {
    for a in m.axes() {
        w.message(1, |w| {
            w.string(1, a.name)?;
            w.message(2, |w| {
                w.string(1, a.entity_id)?;
                w.string(2, a.subject)?;
                w.string(3, a.source_id)?;
                w.bool(4, a.unipolar)?;
                w.bool(5, a.invert)
            })
        })?;
    }
    w.float(2, m.min_interval_s)?;
    w.float(3, m.max_axis_age_s)
}

/// `keelson.Holder`, a claimant as Keelson names it.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct HolderWire<'a> {
    pub caller: &'a str,
    pub operator: &'a str,
}

/// `ControlOwnershipState.Axis.Input`.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AxisInput {
    None = 1,
    Live = 2,
    Stale = 3,
}

/// One axis of the state.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct AxisStateWire<'a> {
    pub name: &'a str,
    /// Empty with no input.
    pub source_key: &'a str,
    pub input: AxisInput,
    pub input_since: WallTime,
}

/// `keelson.ControlOwnershipState` for the one group, "motion", with what
/// the conn node keeps: no pending request, no takeover, no fallback owner.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct OwnershipStateWire<'a> {
    pub owner: Option<HolderWire<'a>>,
    pub since: WallTime,
    pub axes: [AxisStateWire<'a>; 2],
    pub fallback_after_s: f32,
}

/// The one control group: owning it is holding the conn.
pub const GROUP: &str = "motion";

/// `ControlOwnershipState.Axis.OnStale.ON_STALE_NEUTRAL`.
const ON_STALE_NEUTRAL: i32 = 2;

pub fn ownership_state(w: &mut Writer<'_>, s: &OwnershipStateWire<'_>) -> Result<(), Overflow> {
    w.string(1, GROUP)?;
    if let Some(owner) = s.owner {
        w.message(2, |w| {
            w.string(2, owner.caller)?;
            w.string(3, owner.operator)
        })?;
    }
    w.message(3, |w| crate::timestamp(w, s.since))?;
    for axis in &s.axes {
        w.message(6, |w| {
            w.string(1, axis.name)?;
            w.string(2, axis.source_key)?;
            w.enumeration(3, axis.input as i32)?;
            w.message(4, |w| crate::timestamp(w, axis.input_since))?;
            w.enumeration(5, ON_STALE_NEUTRAL)
        })?;
    }
    w.float(8, s.fallback_after_s)
}
