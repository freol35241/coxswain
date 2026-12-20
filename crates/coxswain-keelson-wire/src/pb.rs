//! A protobuf encoder into a caller's buffer: proto3 rules as prost applies
//! them (scalars at their default are omitted, a present submessage is
//! always written, fields in the order written), and minimal varints, so
//! the output matches prost byte for byte.

/// The buffer was too small.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Overflow;

const VARINT: u32 = 0;
const FIXED32: u32 = 5;
const FIXED64: u32 = 1;
const LEN: u32 = 2;
/// The most bytes a length prefix can take for a buffer under 4 GiB.
const MAX_LEN_PREFIX: usize = 5;

pub struct Writer<'a> {
    buf: &'a mut [u8],
    len: usize,
}

impl<'a> Writer<'a> {
    pub fn new(buf: &'a mut [u8]) -> Self {
        Self { buf, len: 0 }
    }

    /// Bytes written so far.
    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf[..self.len]
    }

    fn byte(&mut self, b: u8) -> Result<(), Overflow> {
        *self.buf.get_mut(self.len).ok_or(Overflow)? = b;
        self.len += 1;
        Ok(())
    }

    fn varint(&mut self, mut v: u64) -> Result<(), Overflow> {
        while v >= 0x80 {
            self.byte((v as u8) | 0x80)?;
            v >>= 7;
        }
        self.byte(v as u8)
    }

    fn tag(&mut self, field: u32, wire: u32) -> Result<(), Overflow> {
        self.varint(u64::from(field << 3 | wire))
    }

    pub fn uint(&mut self, field: u32, v: u64) -> Result<(), Overflow> {
        if v == 0 {
            return Ok(());
        }
        self.tag(field, VARINT)?;
        self.varint(v)
    }

    /// int64: two's complement, so a negative value takes ten bytes.
    pub fn int64(&mut self, field: u32, v: i64) -> Result<(), Overflow> {
        self.uint(field, v as u64)
    }

    /// int32 and enums: sign-extended to 64 bits, as protobuf requires.
    pub fn int32(&mut self, field: u32, v: i32) -> Result<(), Overflow> {
        self.uint(field, i64::from(v) as u64)
    }

    pub fn enumeration(&mut self, field: u32, v: i32) -> Result<(), Overflow> {
        self.int32(field, v)
    }

    pub fn bool(&mut self, field: u32, v: bool) -> Result<(), Overflow> {
        self.uint(field, u64::from(v))
    }

    /// float. Omitted at 0.0, as prost omits it.
    pub fn float(&mut self, field: u32, v: f32) -> Result<(), Overflow> {
        if v == 0.0 {
            return Ok(());
        }
        self.tag(field, FIXED32)?;
        for b in v.to_le_bytes() {
            self.byte(b)?;
        }
        Ok(())
    }

    /// double. Omitted at 0.0, as prost omits it.
    pub fn double(&mut self, field: u32, v: f64) -> Result<(), Overflow> {
        if v == 0.0 {
            return Ok(());
        }
        self.tag(field, FIXED64)?;
        for b in v.to_le_bytes() {
            self.byte(b)?;
        }
        Ok(())
    }

    /// `repeated double`, packed as proto3 packs it. Omitted when empty.
    pub fn packed_doubles(&mut self, field: u32, v: &[f64]) -> Result<(), Overflow> {
        if v.is_empty() {
            return Ok(());
        }
        self.tag(field, LEN)?;
        self.varint(8 * v.len() as u64)?;
        for x in v {
            for b in x.to_le_bytes() {
                self.byte(b)?;
            }
        }
        Ok(())
    }

    /// fixed32. Omitted at 0, as prost omits it.
    pub fn fixed32(&mut self, field: u32, v: u32) -> Result<(), Overflow> {
        if v == 0 {
            return Ok(());
        }
        self.tag(field, FIXED32)?;
        for b in v.to_le_bytes() {
            self.byte(b)?;
        }
        Ok(())
    }

    pub fn bytes(&mut self, field: u32, v: &[u8]) -> Result<(), Overflow> {
        if v.is_empty() {
            return Ok(());
        }
        self.tag(field, LEN)?;
        self.varint(v.len() as u64)?;
        let end = self.len.checked_add(v.len()).ok_or(Overflow)?;
        self.buf
            .get_mut(self.len..end)
            .ok_or(Overflow)?
            .copy_from_slice(v);
        self.len = end;
        Ok(())
    }

    pub fn string(&mut self, field: u32, v: &str) -> Result<(), Overflow> {
        self.bytes(field, v.as_bytes())
    }

    /// A string formatted in place. Omitted if it comes out empty.
    pub fn string_fmt(
        &mut self,
        field: u32,
        args: core::fmt::Arguments<'_>,
    ) -> Result<(), Overflow> {
        self.length_delimited(field, false, |w| {
            core::fmt::Write::write_fmt(w, args).map_err(|_| Overflow)
        })
    }

    /// A submessage: always written when called, even if empty, as prost
    /// writes a `Some` submessage.
    pub fn message(
        &mut self,
        field: u32,
        body: impl FnOnce(&mut Writer<'_>) -> Result<(), Overflow>,
    ) -> Result<(), Overflow> {
        self.length_delimited(field, true, body)
    }

    /// A bytes field whose content `body` encodes (a sealed payload).
    /// Omitted if empty, like any bytes field.
    pub fn bytes_with(
        &mut self,
        field: u32,
        body: impl FnOnce(&mut Writer<'_>) -> Result<(), Overflow>,
    ) -> Result<(), Overflow> {
        self.length_delimited(field, false, body)
    }

    /// Writes the body past room for the tag and the largest length
    /// prefix, then moves it down behind the actual (minimal) ones.
    fn length_delimited(
        &mut self,
        field: u32,
        keep_empty: bool,
        body: impl FnOnce(&mut Writer<'_>) -> Result<(), Overflow>,
    ) -> Result<(), Overflow> {
        let start = self.len;
        let scratch = start + 5 + MAX_LEN_PREFIX;
        let body_len = {
            let tail = self.buf.get_mut(scratch..).ok_or(Overflow)?;
            let mut inner = Writer::new(tail);
            body(&mut inner)?;
            inner.len
        };
        if body_len == 0 && !keep_empty {
            return Ok(());
        }
        self.tag(field, LEN)?;
        self.varint(body_len as u64)?;
        self.buf.copy_within(scratch..scratch + body_len, self.len);
        self.len += body_len;
        Ok(())
    }
}

impl core::fmt::Write for Writer<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let end = self.len + s.len();
        let dst = self.buf.get_mut(self.len..end).ok_or(core::fmt::Error)?;
        dst.copy_from_slice(s.as_bytes());
        self.len = end;
        Ok(())
    }
}
