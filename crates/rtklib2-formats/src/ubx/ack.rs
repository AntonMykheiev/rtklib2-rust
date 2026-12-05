//! UBX-ACK-ACK and UBX-ACK-NAK (3.9 of UBX-22008968 R01).
//!
//! The receiver answers a UBX-CFG message with one of them (3.5.1).

use super::Message;
use super::frame::Fields;
use crate::Error;

/// Class of the UBX-ACK messages (3.9).
const CLASS_ACK: u8 = 0x05;

/// Id of UBX-ACK-NAK (3.9.2).
const ID_NAK: u8 = 0x00;

/// Id of UBX-ACK-ACK (3.9.1).
const ID_ACK: u8 = 0x01;

/// Byte offset of `clsID` in the payload (3.9.1, 3.9.2).
const CLS_ID_AT: usize = 0;

/// Byte offset of `msgID` in the payload (3.9.1, 3.9.2).
const MSG_ID_AT: usize = 1;

/// Size of the payload of both messages: `clsID` and `msgID` (3.9.1, 3.9.2).
const PAYLOAD_LEN: usize = 2;

/// UBX-ACK-ACK (0x05 0x01, 3.9.1): the receiver processed the message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AckAck {
    /// Class of the acknowledged message (`clsID`).
    pub class: u8,
    /// Id of the acknowledged message (`msgID`).
    pub id: u8,
}

/// UBX-ACK-NAK (0x05 0x00, 3.9.2): the receiver rejected the message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AckNak {
    /// Class of the rejected message (`clsID`).
    pub class: u8,
    /// Id of the rejected message (`msgID`).
    pub id: u8,
}

/// Reads `clsID` and `msgID` of an ACK message.
fn read(id: u8, payload: &[u8]) -> Result<(u8, u8), Error> {
    let fields = Fields::new(CLASS_ACK, id, payload);
    fields.expect_len(PAYLOAD_LEN)?;
    Ok((fields.u1(CLS_ID_AT)?, fields.u1(MSG_ID_AT)?))
}

impl Message for AckAck {
    const CLASS: u8 = CLASS_ACK;
    const ID: u8 = ID_ACK;
    const NAME: &'static str = "ACK-ACK";

    fn from_payload(payload: &[u8]) -> Result<AckAck, Error> {
        let (class, id) = read(Self::ID, payload)?;
        Ok(AckAck { class, id })
    }
}

impl Message for AckNak {
    const CLASS: u8 = CLASS_ACK;
    const ID: u8 = ID_NAK;
    const NAME: &'static str = "ACK-NAK";

    fn from_payload(payload: &[u8]) -> Result<AckNak, Error> {
        let (class, id) = read(Self::ID, payload)?;
        Ok(AckNak { class, id })
    }
}

#[cfg(test)]
mod tests {
    use super::super::Frame;
    use super::*;

    // Source of the bytes: 3.9.1 and 3.9.2 (payload: clsID U1, msgID U1). The
    // payload `06 8a` is CFG-VALSET (class 0x06, id 0x8a).

    #[test]
    fn decode_ack_ack() {
        let frame = Frame::new(0x05, 0x01, vec![0x06, 0x8a]).unwrap();
        let ack = frame.decode::<AckAck>().unwrap().unwrap();
        assert_eq!(
            ack,
            AckAck {
                class: 0x06,
                id: 0x8a
            }
        );
        assert!(frame.decode::<AckNak>().is_none());
    }

    #[test]
    fn decode_ack_nak() {
        let frame = Frame::new(0x05, 0x00, vec![0x06, 0x8b]).unwrap();
        let nak = frame.decode::<AckNak>().unwrap().unwrap();
        assert_eq!(
            nak,
            AckNak {
                class: 0x06,
                id: 0x8b
            }
        );
        assert!(frame.decode::<AckAck>().is_none());
    }

    #[test]
    fn wrong_payload_size_is_an_error() {
        for payload in [vec![0x06], vec![0x06, 0x8a, 0x00], vec![]] {
            let ack = Frame::new(0x05, 0x01, payload.clone()).unwrap();
            assert!(matches!(
                ack.decode::<AckAck>(),
                Some(Err(Error::Ubx {
                    class: 0x05,
                    id: 0x01,
                    ..
                }))
            ));
            let nak = Frame::new(0x05, 0x00, payload).unwrap();
            assert!(matches!(
                nak.decode::<AckNak>(),
                Some(Err(Error::Ubx {
                    class: 0x05,
                    id: 0x00,
                    ..
                }))
            ));
        }
    }
}
