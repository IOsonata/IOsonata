/**-------------------------------------------------------------------------
@file	bt_smp.h

@brief	Bluetooth Security Manager Protocol (SMP)

Generic implementation & definitions of Bluetooth Security Manager Protocol

L2CAP channel 6

@author	Hoang Nguyen Hoan
@date	Nov. 7, 2022

@license

MIT License

Copyright (c) 2022, I-SYST, all rights reserved

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

----------------------------------------------------------------------------*/
#ifndef __BT_SMP_H__
#define __BT_SMP_H__

#include <inttypes.h>
#include <stddef.h>

#include "bluetooth/bt_l2cap.h"
#include "bluetooth/bt_hci.h"
#include "crypto/icrypto.h"

// SMP-internal crypto return codes used by the state machine. Mapped from the
// generic CRYPTO_STATUS by the dispatch wrappers in bt_smp.cpp. PENDING parks
// the state machine for a controller/secure async completion.
#define BT_SMP_CRYPTO_OK		0
#define BT_SMP_CRYPTO_PENDING	1
#define BT_SMP_CRYPTO_BUSY		2
#define BT_SMP_CRYPTO_FAIL		(-1)

/** @addtogroup Bluetooth
  * @{
  */

#define BT_SMP_CODE_PAIRING_REQ						1
#define BT_SMP_CODE_PAIRING_RSP						2
#define BT_SMP_CODE_PAIRING_CONFIRM					3
#define BT_SMP_CODE_PAIRING_RANDOM					4
#define BT_SMP_CODE_PAIRING_FAILED					5
#define BT_SMP_CODE_PAIRING_ENCRYP_INFO				6
#define BT_SMP_CODE_PAIRING_CENTRAL_ID				7
#define BT_SMP_CODE_PAIRING_ID_INFO					8
#define BT_SMP_CODE_PAIRING_ID_ADDR_INFO			9
#define BT_SMP_CODE_PAIRING_SIGNING_INFO			0xA
#define BT_SMP_CODE_PAIRING_SECURITY_REQ			0xB
#define BT_SMP_CODE_PAIRING_PUBLIC_KEY				0xC
#define BT_SMP_CODE_PAIRING_DHKEY_CHECK				0xD
#define BT_SMP_CODE_PAIRING_KEYPRESS_NOTIF			0xE

// IO capability values (Vol 3, Part H, 3.5.1).
#define BT_SMP_IOCAPS_DISPLAY_ONLY					0
#define BT_SMP_IOCAPS_DISPLAY_YESNO					1
#define BT_SMP_IOCAPS_KEYBOARD_ONLY					2
#define BT_SMP_IOCAPS_NO_INPUT_NO_OUTPUT			3
#define BT_SMP_IOCAPS_KEYBOARD_DISPLAY				4

#define BT_SMP_OOB_AUTH_NOT_PRESENT					0	//!< OOB Authentication data not present
#define BT_SMP_OOB_AUTH_PRESENT 					1	//!< OOB Authentication data from remote device present

// Association models selected from the IO capability mapping (Core spec
// Vol 3 Part H, 2.3.5.1, Table 2.8, LE Secure Connections). JUST_WORKS is
// unauthenticated. NUMERIC_COMPARISON, PASSKEY_ENTRY and OOB are MITM
// protected and raise the link to an authenticated level on success.
#define BT_SMP_MODEL_JUST_WORKS						0
#define BT_SMP_MODEL_NUMERIC_COMPARISON				1
#define BT_SMP_MODEL_PASSKEY_ENTRY					2
#define BT_SMP_MODEL_OOB							3

// Passkey value passed to BtSmpPasskeyReply to reject / cancel entry. Any value
// above the 6 digit range is treated as a cancel.
#define BT_SMP_PASSKEY_INVALID						0xFFFFFFFFu

// AuthReq flags (Vol 3, Part H, 3.5.1, Figure 3.3).
#define BT_SMP_AUTHREQ_BONDING_FLAG_MASK			(3<<0)
#define BT_SMP_AUTHREQ_BONDING_FLAG_NO_BONDING		(0<<0)	//!< No bonding
#define BT_SMP_AUTHREQ_BONDING_FLAG_BONDING			(1<<0)	//!< Bonding requested
#define BT_SMP_AUTHREQ_MITM							(1<<2)	//!< MITM protection requested
#define BT_SMP_AUTHREQ_SC							(1<<3)	//!< LE Secure Connections supported
#define BT_SMP_AUTHREQ_KEYPRESS						(1<<4)	//!< Keypress notifications
#define BT_SMP_AUTHREQ_CT2							(1<<5)	//!< h7 key derivation supported
#define BT_SMP_AUTHREQ_RFU_MASK						(3<<6)

// Key distribution flags (Vol 3, Part H, 3.6.1).
#define BT_SMP_KEYDIST_ENCKEY						(1<<0)	//!< Distribute LTK (legacy) / not used in SC
#define BT_SMP_KEYDIST_IDKEY						(1<<1)	//!< Distribute IRK + identity address
#define BT_SMP_KEYDIST_SIGNKEY						(1<<2)	//!< Distribute CSRK
#define BT_SMP_KEYDIST_LINKKEY						(1<<3)	//!< Derive BR/EDR link key

// Pairing Failed reason codes (Vol 3, Part H, 3.5.5, Table 3.7).
#define BT_SMP_ERR_PASSKEY_ENTRY_FAILED				0x01
#define BT_SMP_ERR_OOB_NOT_AVAILABLE				0x02
#define BT_SMP_ERR_AUTHEN_REQUIREMENTS				0x03
#define BT_SMP_ERR_CONFIRM_VALUE_FAILED				0x04
#define BT_SMP_ERR_PAIRING_NOT_SUPPORTED			0x05
#define BT_SMP_ERR_ENC_KEY_SIZE						0x06
#define BT_SMP_ERR_CMD_NOT_SUPPORTED				0x07
#define BT_SMP_ERR_UNSPECIFIED						0x08
#define BT_SMP_ERR_REPEATED_ATTEMPTS				0x09
#define BT_SMP_ERR_INVALID_PARAMS					0x0A
#define BT_SMP_ERR_DHKEY_CHECK_FAILED				0x0B
#define BT_SMP_ERR_NUMERIC_COMPARISON_FAILED		0x0C
#define BT_SMP_ERR_BREDR_PAIRING_IN_PROGRESS		0x0D
#define BT_SMP_ERR_CROSS_TRANSP_NOT_ALLOWED			0x0E
#define BT_SMP_ERR_KEY_REJECTED						0x0F

#define BT_SMP_MAX_ENC_KEY_SIZE						16
#define BT_SMP_MIN_ENC_KEY_SIZE						7	//!< Spec absolute floor (Core Vol 3 Part H 2.3.4)

/// Locally-enforced minimum encryption key size. Defaults to the spec floor (7)
/// for interoperability; a security-sensitive build raises it (16 for full LE
/// Secure Connections entropy) to refuse a KNOB-style key-size downgrade, where
/// an active MITM rewrites the MaxKeySize octet in the Pairing Request/Response
/// to force both sides down to 56-bit keys. Must be within 7..16.
#ifndef BT_SMP_CFG_MIN_ENC_KEY_SIZE
#define BT_SMP_CFG_MIN_ENC_KEY_SIZE					BT_SMP_MIN_ENC_KEY_SIZE
#endif

#if (BT_SMP_CFG_MIN_ENC_KEY_SIZE < BT_SMP_MIN_ENC_KEY_SIZE) || (BT_SMP_CFG_MIN_ENC_KEY_SIZE > BT_SMP_MAX_ENC_KEY_SIZE)
#error "BT_SMP_CFG_MIN_ENC_KEY_SIZE must be between BT_SMP_MIN_ENC_KEY_SIZE (7) and BT_SMP_MAX_ENC_KEY_SIZE (16)"
#endif

/// SMP pairing timeout in milliseconds (Core Vol 3 Part H 3.4). If a pairing
/// makes no progress within this window it is failed and no further SMP is
/// accepted on the link until it disconnects.
#ifndef BT_SMP_TIMEOUT_MS
#define BT_SMP_TIMEOUT_MS							30000
#endif

/// Fast per-connection lockout. The identity-scoped repeated-attempt policy
/// below is normative; this local counter is defense in depth so one connection
/// cannot burn CPU continuously between identity-policy checks.
#ifndef BT_SMP_MAX_PAIR_ATTEMPTS
#define BT_SMP_MAX_PAIR_ATTEMPTS					3
#endif

/// Repeated-attempt policy (Core Vol 3 Part H 2.3.6).
///
/// The verifier waits after a failed pairing before initiating or responding to
/// the same claimant again. Each failure doubles the interval up to the cap.
/// After a quiet period the exponent is reduced one step; repeated quiet periods
/// therefore reduce the future waiting interval exponentially to the minimum.
///
/// These are local policy values, not protocol fields. State is kept in RAM so
/// an unauthenticated peer cannot force flash wear merely by failing pairing.
#ifndef BT_SMP_REPEAT_MIN_WAIT_MS
#define BT_SMP_REPEAT_MIN_WAIT_MS				1000U
#endif
#ifndef BT_SMP_REPEAT_MAX_WAIT_MS
#define BT_SMP_REPEAT_MAX_WAIT_MS				3600000U
#endif
#ifndef BT_SMP_REPEAT_DECAY_MS
#define BT_SMP_REPEAT_DECAY_MS					3600000U
#endif
#ifndef BT_SMP_REPEAT_TRACK_MAX
#define BT_SMP_REPEAT_TRACK_MAX					8
#endif

#if BT_SMP_REPEAT_MIN_WAIT_MS == 0 || \
	BT_SMP_REPEAT_MAX_WAIT_MS < BT_SMP_REPEAT_MIN_WAIT_MS || \
	BT_SMP_REPEAT_MAX_WAIT_MS >= 0x80000000U || \
	BT_SMP_REPEAT_DECAY_MS == 0 || BT_SMP_REPEAT_TRACK_MAX == 0
#error "Invalid Bluetooth repeated-attempt policy"
#endif

/// SMP pairing phase. Drives the per-link state machine in bt_smp.cpp.
/// The responder (peripheral) path is implemented end to end; the
/// initiator (central) path reuses the same states with the roles of the
/// confirm/random exchange swapped.
typedef enum __Bt_Smp_State {
	BT_SMP_STATE_IDLE = 0,			//!< No pairing in progress
	BT_SMP_STATE_PAIR_RSP_SENT,		//!< Sent Pairing Response, waiting for peer
	BT_SMP_STATE_PUBKEY_WAIT,		//!< SC: waiting for peer public key
	BT_SMP_STATE_PUBKEY_LOCAL_WAIT,	//!< SC: waiting for local P-256 key from controller
	BT_SMP_STATE_DHKEY_WAIT,		//!< SC: waiting for DHKey from controller
	BT_SMP_STATE_CONFIRM_WAIT,		//!< Waiting for peer Pairing Confirm
	BT_SMP_STATE_RANDOM_WAIT,		//!< Waiting for peer Pairing Random
	BT_SMP_STATE_DHKEY_CHECK_WAIT,	//!< SC: waiting for peer DHKey Check
	BT_SMP_STATE_NUMERIC_WAIT,		//!< SC: waiting for user numeric comparison confirm
	BT_SMP_STATE_PASSKEY_WAIT,		//!< SC: input side waiting for user passkey entry
	BT_SMP_STATE_LTK_WAIT,			//!< Waiting for controller LTK request (enc start)
	BT_SMP_STATE_KEYDIST,			//!< Distributing / receiving transport keys
	BT_SMP_STATE_DONE				//!< Pairing complete, link encrypted
} BtSmpState_t;

/// Per-link security key material. For bonded peers it is the record the
/// application persists and reloads on reconnect.
typedef struct __Bt_Smp_Keys {
	uint8_t  Ltk[16];				//!< Peer-distributed legacy LTK; for SC, the shared derived LTK
	uint8_t  Irk[16];				//!< Identity Resolving Key (peer)
	uint8_t  Csrk[16];				//!< Connection Signature Resolving Key (peer)
	uint64_t Rand;					//!< Peer-distributed LTK Rand (legacy; 0 for SC)
	uint16_t Ediv;					//!< Peer-distributed LTK EDIV (legacy; 0 for SC)
	uint8_t  LocalLtk[16];			//!< LTK distributed by this device for legacy role reversal
	uint64_t LocalRand;				//!< Local-distributed LTK Rand (legacy only)
	uint16_t LocalEdiv;				//!< Local-distributed LTK EDIV (legacy only)
	uint8_t  EncKeySize;			//!< Negotiated encryption key size, bytes
	uint8_t  IdAddrType;			//!< Peer identity address type
	uint8_t  IdAddr[6];				//!< Peer identity address
	bool     bAuthenticated;		//!< true if MITM-protected (passkey/numeric/OOB)
	bool     bSc;					//!< true if produced by LE Secure Connections
	bool     bValid;				//!< true once the key set is populated
} BtSmpKeys_t;

/// Per-link SMP context. Held inside the peer record; allocated/freed with
/// the link. Holds transient pairing state that must not leak across
/// connections (the pre-refactor globals did exactly that).
typedef struct __Bt_Smp_Ctx {
	BtSmpState_t State;				//!< Current pairing state
	uint8_t  PReq[7];				//!< Cached Pairing Request PDU (for confirm calc)
	uint8_t  PRsp[7];				//!< Cached Pairing Response PDU (for confirm calc)
	uint8_t  IoCaps;				//!< Local IO capability in use
	uint8_t  AuthReq;				//!< Negotiated AuthReq
	uint8_t  PeerAuthReq;			//!< Peer-requested AuthReq
	uint8_t  Model;					//!< Selected association model (BT_SMP_MODEL_*)
	uint8_t  EncKeySize;			//!< Pending negotiated key size until commit
	bool     bAuthenticated;		//!< Pending MITM result until encryption succeeds
	bool     bSc;					//!< true if SC negotiated for this pairing
	bool     bInitiator;			//!< true if local device is the SMP initiator (central)
	uint8_t  Tk[16];				//!< Temporary Key (legacy) / 0 for Just Works
	uint8_t  LocalRand[16];			//!< Local random (Mrand / Srand)
	uint8_t  PeerRand[16];			//!< Peer random
	uint8_t  LocalConfirm[16];		//!< Local confirm value
	uint8_t  PeerConfirm[16];		//!< Peer confirm value
	uint8_t  LocalPubKey[64];		//!< SC: local P-256 public key (X||Y)
	uint8_t  PeerPubKey[64];		//!< SC: peer P-256 public key (X||Y)
	uint8_t  DhKey[32];				//!< SC: computed DHKey
	uint8_t  EcdhKeyCtx[CRYPTO_KEYCTX_MAX] CRYPTO_ALIGNED(CRYPTO_KEYCTX_ALIGN_MAX);	//!< SC: provider key context
	uint8_t  Mackey[16];			//!< SC: MacKey from f5
	uint8_t  Ltk[16];				//!< Derived/working LTK
	uint32_t Passkey;				//!< Passkey Entry: 6 digit value 0..999999
	uint8_t  PkRound;				//!< Passkey Entry: current round 0..19
	bool     bPkDisplay;			//!< Passkey Entry: true if local displays, false if local inputs
	bool     bPkReady;				//!< Passkey Entry: true once Passkey is known
	bool     bPkPeerCommit;			//!< Passkey Entry: peer Confirm buffered before Passkey was entered
	bool     bOobPeerData;			//!< OOB: peer OOB data was provided for this pairing
	uint8_t  OobLocalRand[16];		//!< OOB: local random distributed out of band (SMP order)
	uint8_t  OobPeerRand[16];		//!< OOB: peer random received out of band (SMP order)
	uint8_t  OobPeerConfirm[16];	//!< OOB: peer confirm received out of band (SMP order)
	uint8_t  KeyDistExp;			//!< Phase-3 peer key-distribution bits still expected (BT_SMP_KEYDIST_*)
	uint32_t TmrStart;				//!< BtSmpMsTick() when the current pairing started (SMP timeout anchor)
	uint8_t  FailCount;				//!< Failed pairing attempts on this link (repeated-attempts guard)
	bool     bLocked;				//!< Link locked after timeout / repeated attempts; reject all SMP until disconnect
} BtSmpCtx_t;

#pragma pack(push, 1)

typedef struct __Bt_Smp_Packet {
	uint8_t Code;
	uint8_t Data[64];			//!< Max data size is 65 byte secure or 23 non secure
} BtSmpPacket_t;

typedef struct __Bt_Smp_Paring_Req {
	uint8_t Code;				//!< SMP code
	uint8_t IOCaps;				//!< IO capability
	uint8_t OOBFlag;			//!< OOB data flag
	uint8_t AuthReq;			//!< Authentication requirements
	uint8_t MaxKeySize;			//!< Max encryption key size in bytes
	uint8_t InitiatorKeyDist;	//!< Initiator key distribution
	uint8_t ResponderKeyDist;	//!< Responder key distribution
} BtSmpPairingReq_t;

typedef BtSmpPairingReq_t BtSmpPairingRsp_t;

typedef struct __Bt_Smp_Pairing_Confirm {
	uint8_t Code;				//!< SMP code
	uint8_t Value[16];
} BtSmpPairingConfirm_t;

typedef struct __Bt_Smp_Pairing_Random {
	uint8_t Code;				//!< SMP code
	uint8_t Value[16];
} BtSmpPairingRandom_t;

typedef struct __Bt_Smp_Pairing_Failed {
	uint8_t Code;				//!< SMP code
	uint8_t Reason;				//!< Pairing Failed reason
} BtSmpPairingFailed_t;

typedef struct __Bt_Smp_Public_Key {
	uint8_t Code;				//!< SMP code
	uint8_t KeyX[32];			//!< P-256 public key X coordinate
	uint8_t KeyY[32];			//!< P-256 public key Y coordinate
} BtSmpPublicKey_t;

typedef struct __Bt_Smp_DHKey_Check {
	uint8_t Code;				//!< SMP code
	uint8_t Value[16];			//!< Ea / Eb
} BtSmpDhKeyCheck_t;

typedef struct __Bt_Smp_Encrypt_Info {
	uint8_t Code;				//!< SMP code
	uint8_t Ltk[16];			//!< Long Term Key (legacy distribution)
} BtSmpEncryptInfo_t;

typedef struct __Bt_Smp_Central_Id {
	uint8_t  Code;				//!< SMP code
	uint16_t Ediv;				//!< EDIV
	uint64_t Rand;				//!< Rand
} BtSmpCentralId_t;

typedef struct __Bt_Smp_Id_Info {
	uint8_t Code;				//!< SMP code
	uint8_t Irk[16];			//!< Identity Resolving Key
} BtSmpIdInfo_t;

typedef struct __Bt_Smp_Id_Addr_Info {
	uint8_t Code;				//!< SMP code
	uint8_t AddrType;			//!< Identity address type
	uint8_t Addr[6];			//!< Identity address
} BtSmpIdAddrInfo_t;

typedef struct __Bt_Smp_Signing_Info {
	uint8_t Code;				//!< SMP code
	uint8_t Csrk[16];			//!< Connection Signature Resolving Key
} BtSmpSigningInfo_t;

typedef struct __Bt_Smp_Security_Req {
	uint8_t Code;				//!< SMP code
	uint8_t AuthReq;			//!< Authentication requirements
} BtSmpSecurityReq_t;

#pragma pack(pop)

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief	Process an inbound SMP PDU (L2CAP CID 6).
 *
 * Now takes the connection handle: every reply this function emits, and the
 * LTK reply it ultimately triggers, are addressed by handle. The previous
 * signature dropped it, which made any response impossible on a multi-link
 * stack.
 *
 * @param	pDev		HCI device the link belongs to.
 * @param	ConnHdl		Connection handle the PDU arrived on.
 * @param	pSmp		SMP payload (points at L2CAP Smp field, not the header).
 * @param	Len			SMP payload length in bytes (L2CAP Hdr.Len).
 */
void BtProcessSmpData(BtHciDevice_t * const pDev, uint16_t ConnHdl,
					  BtL2CapSmp_t * const pSmp, size_t Len);

/// SMP entry points the HCI host calls. The host reaches SMP only through
/// this table, which BtSmpInit registers. A build that never calls BtSmpInit
/// has no reference from the host to the SMP module and does not link it.
typedef struct __Bt_Hci_Smp_Handler {
	void (*Data)(BtHciDevice_t * const pDev, uint16_t ConnHdl,
				 BtL2CapSmp_t * const pSmp, size_t Len);		//!< SMP PDU received on the Security Manager channel
	void (*LtkRequest)(BtHciDevice_t * const pDev, uint16_t ConnHdl,
					   uint64_t Rand, uint16_t Ediv);			//!< LE Long Term Key Request event
	void (*LocalPubKeyReady)(BtHciDevice_t * const pDev, uint8_t Status,
							 const uint8_t *pKeyX, const uint8_t *pKeyY);	//!< LE Read Local P-256 Public Key Complete event
	void (*DhKeyReady)(BtHciDevice_t * const pDev, uint8_t Status,
					   const uint8_t *pDhKey);					//!< LE Generate DHKey Complete event
	void (*EncryptionChanged)(BtHciDevice_t * const pDev, uint16_t ConnHdl,
							  uint8_t Status, uint8_t Enabled);	//!< Encryption Change event
	void (*Disconnected)(uint16_t ConnHdl);					//!< Link down, release the SMP link state
} BtHciSmpHandler_t;

/**
 * @brief	Register the SMP entry points with the HCI host.
 *
 * Called by BtSmpInit. Without a registered handler the host refuses a
 * pairing as not supported and answers an LTK request with the negative
 * reply.
 *
 * @param	pHandler	Pointer to the handler table, NULL to remove it.
 */
void BtHciSmpHandlerSet(const BtHciSmpHandler_t *pHandler);

/**
 * @brief	Controller LE Long Term Key Request handler.
 *
 * Called from the HCI LE event path on BT_HCI_EVT_LE_LONGTERM_KEY_RQST.
 * Looks up the peer's stored/just-derived LTK and issues the positive or
 * negative LTK reply. This is the step that actually starts link
 * encryption; without it the peripheral never encrypts and the central
 * times out.
 */
void BtSmpProcessLtkRequest(BtHciDevice_t * const pDev, uint16_t ConnHdl,
							uint64_t Rand, uint16_t Ediv);

/**
 * @brief	Peripheral-initiated security. Sends an SMP Security Request on the
 *			given connection to prompt the central to encrypt (with an existing
 *			bond) or start pairing. Call from the connection-established hook
 *			when the peripheral wants a secure/bonded link.
 */
void BtSmpRequestSecurity(uint16_t ConnHdl);

/**
 * @brief	Central-initiated security (SMP initiator role). Call from the
 *			connection-established hook when the local device is the central and
 *			wants a secure/bonded link. If a Secure Connections bond already
 *			exists for the peer address it re-encrypts from the stored LTK;
 *			otherwise it sends a Pairing Request and runs the SC initiator
 *			exchange. This build is LE Secure Connections, Just Works only.
 */
void BtSmpStartPairing(uint16_t ConnHdl);

/**
 * @brief	Release the SMP link state for a connection. Call from the
 *			disconnection hook to free the per-connection pairing context.
 */
void BtSmpDisconnected(uint16_t ConnHdl);

/**
 * @brief	Check the Core repeated-attempt waiting interval for this claimant.
 *
 * A bonded RPA is normalized to its distributed identity; otherwise the live
 * peer address is used. The state survives disconnect/reconnect in RAM.
 * Now is the port's monotonic millisecond counter.
 */
bool BtSmpPairingAttemptAllowed(uint16_t ConnHdl, uint32_t Now);

/** Record a failed pairing and start or exponentially increase its wait. */
void BtSmpPairingAttemptFailed(uint16_t ConnHdl, uint32_t Now);

/**
 * A successful pairing may reveal a stable peer identity. Migrate any
 * raw-address attempt history to that identity, but do not reset the penalty:
 * Core Vol 3 Part H 2.3.6 decreases it only through failure-free time.
 */
void BtSmpPairingAttemptSucceeded(uint16_t ConnHdl);

/**
 * @brief	Millisecond tick for the SMP pairing timeout (Core Vol 3 Part H 3.4).
 *
 * Weak default returns 0, so the timeout is inert on ports that do not supply a
 * clock: elapsed time is always 0 and a pairing never times out. An app with a
 * running millisecond counter overrides this to enable the timeout. The value
 * only needs to advance in milliseconds; wrap-around is handled.
 */
uint32_t BtSmpMsTick(void);

/**
 * @brief	Fail and lock any pairing that has exceeded BT_SMP_TIMEOUT_MS.
 *
 * Call periodically from the application main loop (or a timer). A stalled
 * pairing produces no further SMP PDUs, so this external tick fires the timeout
 * for a peer that connects, starts pairing, then stops sending. Has no effect
 * until BtSmpMsTick() is overridden with a running millisecond counter.
 */
void BtSmpTimeoutCheck(void);

/**
 * @brief	Queue retained crypto work after the Bluetooth event queue empties.
 *
 * Retries a refused enqueue without running crypto or advancing timeouts here.
 */
void BtSmpCheckStatus(void);

/**
 * @brief	Initialise the SMP layer and compose its crypto from engines.
 *
 * SMP needs two primitives - ECDH (P-256) and AES-128 ECB - each supplied by an
 * OO crypto engine (crypto/icrypto.h): a KeyAgreeEngine and a CipherEngine.
 * The application constructs the engine that fills each slot from whatever its
 * target provides: hardware P-256 (Ba414ep on CRACEN, CryptoCc3xx on CC310) or
 * software (CryptoUecc), and AES from the BLE controller (CryptoCtlrSdc). A null
 * or incapable engine leaves that slot disabled and the corresponding operation
 * fails loud. The same engine pointer may be passed for both slots if one engine
 * implements both facets.
 *
 * Randomness is the third slot: an injected RngEngine (crypto/icrypto.h),
 * normally the MCU hardware RNG (CryptoRngNrfInstance and equivalents). SMP
 * treats a draw failure as a pairing failure.
 *
 * The per-link and OOB key contexts are CRYPTO_KEYCTX_MAX bytes. An ECDH
 * engine whose KeyCtxSize() is zero or exceeds that bound is refused and the
 * slot left disabled, so Secure Connections pairing fails cleanly instead of
 * overrunning caller storage.
 *
 * Reinitialization tears the previous composition down through the OLD
 * provider first: pending operations are dropped, the old completion handler
 * is detached, and every link and OOB key context is destroyed by the engine
 * that created it before the new engines are installed.
 *
 * @param	pEcdh	KeyAgreeEngine providing P-256 ECDH.
 * @param	pAes	CipherEngine providing AES-128 ECB.
 * @param	pRng	RngEngine providing security-grade randomness.
 *
 * @return	true when the provided engines were accepted; false when a
 * 			non-null ECDH engine was refused for an unusable key context size
 * 			(the slot is left disabled and SC pairing will fail cleanly).
 */
bool BtSmpInit(KeyAgreeEngine *pEcdh, CipherEngine *pAes, RngEngine *pRng);

/// Configure the local IO capability and authentication requirements. Call
/// after BtSmpInit. When never called the defaults are NoInputNoOutput /
/// bonding + Secure Connections, which resolves to Just Works. The Secure
/// Connections bit is forced set; this build does not pair with legacy.
void BtSmpAuthConfig(uint8_t IoCaps, uint8_t AuthReq);

// Application-facing synchronous security decisions. IOsonata completes the
// protocol transaction; applications must not invoke SMP reply primitives.
// Implement only the callbacks required by the chosen SecExchg capabilities.
// Defaults fail closed. These run in Bluetooth event context and must return
// promptly; never block waiting for console input or another event.
// Return 1 to approve, 0 to reject, -1 for asynchronous user interaction.
// A pending decision is completed with BtAppPairDecision().
int BtAppPairConfirm(uint16_t ConnHdl, uint32_t Number);
void BtAppPairDecision(uint16_t ConnHdl, bool Confirm);
bool BtAppPasskeyShow(uint16_t ConnHdl, uint32_t Passkey);
uint32_t BtAppPasskeyInput(uint16_t ConnHdl);

/// Numeric Comparison user interaction. The SMP core calls this when a pairing
/// selects the Numeric Comparison model: display Value (a 6 digit number) and
/// ask the user whether it matches the value shown on the peer, and return the decision through BtAppPairConfirm.
/// The library performs the protocol reply. The library provides a weak default
/// that rejects the pairing; an application advertising DisplayYesNo or
/// KeyboardDisplay overrides it with a strong definition.
void BtSmpNumericComparison(uint16_t ConnHdl, uint32_t Value);

/// Resume a Numeric Comparison pairing from the application. Call in response
/// to BtSmpNumericComparison: Confirm true when the user reports the values on
/// both devices match, false otherwise. On a false reply pairing aborts; the
/// link is left unencrypted.
void BtSmpNumericComparisonReply(uint16_t ConnHdl, bool Confirm);

/// Passkey Entry display. The SMP core calls this on the device that displays
/// the passkey when a pairing selects the Passkey Entry model: show Passkey (a
/// 6 digit number) to the user. The peer device inputs the same value. The
/// library provides a weak default that does nothing.
void BtSmpPasskeyDisplay(uint16_t ConnHdl, uint32_t Passkey);

/// Passkey Entry request. The SMP core calls this on the device that inputs the
/// passkey: prompt the user for the 6 digit number shown on the peer, then
/// resume by calling BtSmpPasskeyReply. The library provides a weak default
/// that rejects the pairing.
void BtSmpPasskeyRequest(uint16_t ConnHdl);

/// Resume a Passkey Entry pairing from the application. Call in response to
/// BtSmpPasskeyRequest with the value the user entered (0..999999). Pass
/// BT_SMP_PASSKEY_INVALID (or any value above the 6 digit range) to cancel; the
/// pairing then aborts and the link is left unencrypted.
void BtSmpPasskeyReply(uint16_t ConnHdl, uint32_t Passkey);

/**
 * @brief	Generate the local LE Secure Connections OOB data set.
 *
 * Generates the P-256 key pair the next pairing will use, a 16 octet random r
 * and the confirm C = f4(PKx, PKx, r, 0). The application transfers r and C
 * (with the local address) to the peer over the out of band channel. The
 * crypto provider retains the private key; the next pairing reuses this key
 * pair so the confirm stays valid. All values are SMP byte order, low octet
 * first.
 *
 * @param	pDev	Reserved for compatibility; pass NULL. The stack owns the crypto context.
 * @param	pRand	Filled with the 16 octet random r.
 * @param	pConf	Filled with the 16 octet confirm C.
 *
 * @return	0 on success, negative on crypto failure or a pending asynchronous
 *			key generation, which this call does not support.
 */
int BtSmpOobLocalDataGen(BtHciDevice_t * const pDev, uint8_t * const pRand, uint8_t * const pConf);

/**
 * @brief	Provide the peer LE Secure Connections OOB data set.
 *
 * Stores the random and confirm received from the peer over the out of band
 * channel. The next pairing advertises OOB data present, selects the OOB
 * association model and verifies the peer public key against this confirm.
 * Values are SMP byte order, low octet first.
 *
 * @param	pRand	Peer 16 octet random r.
 * @param	pConf	Peer 16 octet confirm C.
 */
void BtSmpOobPeerDataSet(const uint8_t * const pRand, const uint8_t * const pConf);

/**
 * @brief	Discard any pending local and peer OOB data.
 */
void BtSmpOobDataClear(void);

/**
 * @brief	AES-128 ECB engine served by the controller.
 *
 * A CipherEngine whose single operation is one AES-128 ECB block through the
 * HCI LE Encrypt command, defined in bt_crypto_ctlr.cpp. It is a Bluetooth
 * helper, NOT a generic crypto engine: it needs a running controller and is
 * only valid for the AES slot of SMP and of Encrypted Advertising Data. It
 * goes through BtHciCommand, so it serves a controller linked into the image
 * and one behind a UART, IPC or USB link alike.
 *
 * @return	The controller AES engine.
 */
CipherEngine *BtCryptoCtlrInit(void);

/**
 * @brief	Random number engine served by the controller.
 *
 * An RngEngine drawing eight octets per HCI LE Rand command from the entropy
 * source the controller runs on, defined in bt_crypto_ctlr.cpp. Secure, so it
 * fits the RNG slot of SMP and the randomizer of Encrypted Advertising Data.
 * The security module composes it with the AES engine above and the P-256
 * engine the controller port gives (BtHciCtlrKeyAgreeEngine):
 *
 *   BtSmpInit(BtHciCtlrKeyAgreeEngine(), BtCryptoCtlrInit(), BtCryptoCtlrRng());
 *
 * @return	The controller RNG engine.
 */
RngEngine *BtCryptoCtlrRng(void);

/**
 * @brief	The I-SYST crypto commands the controller answers.
 *
 * Asked of the controller once (Crypto Supported, bt_hci.h) and kept until
 * BtCryptoCtlrReset. Zero on a controller without the vendor commands; the
 * engines above then keep to LE Encrypt and LE Rand.
 *
 * @return	BT_HCI_VS_ISYST_CRYPTO_* bits
 */
uint32_t BtCryptoCtlrVendorCrypto(void);

/**
 * @brief	Forget what the controller answered, before it is started again.
 */
void BtCryptoCtlrReset(void);

/**
 * @brief	AES-CMAC engine served by the controller.
 *
 * One vendor command per message, for the SMP functions and the EAD MIC.
 *
 * @return	The engine, or nullptr on a controller without the command, in
 * 			which case the consumer computes CMAC over the AES engine.
 */
MacEngine *BtCryptoCtlrMac(void);

/**
 * @brief	AES-CCM engine served by the controller.
 *
 * One vendor command per packet, for Encrypted Advertising Data.
 *
 * @return	The engine, or nullptr on a controller without the command.
 */
AeadEngine *BtCryptoCtlrAead(void);

/**
 * @brief	SHA-256 engine served by the controller.
 *
 * One command per message of up to 254 octets, one-shot only: the streaming
 * digest a firmware image needs is not served over a link, so DfuImgHash
 * keeps a software SHA-256 on the host. For a key hash or a challenge.
 *
 * @return	The engine, or nullptr on a controller without the command.
 */
HashEngine *BtCryptoCtlrHash(void);

/**
 * @brief	HMAC-SHA-256 engine served by the controller.
 *
 * One command per message, key and message together up to 253 octets.
 *
 * @return	The engine, or nullptr on a controller without the command.
 */
MacEngine *BtCryptoCtlrHmac(void);

/**
 * @brief	ECDSA P-256 engine served by the controller.
 *
 * Verify is the signature check of a firmware image on a host without
 * P-256 of its own: hash the image with a software SHA-256 and give this
 * engine to DfuImgVerify as pSign. Sign is there when the controller has
 * an entropy source.
 *
 * @return	The engine, or nullptr on a controller with neither command.
 */
SignEngine *BtCryptoCtlrSign(void);

/**
 * @brief	Give SMP a CMAC engine.
 *
 * Optional. When set and it answers, the toolbox functions f4, f5, f6, g2,
 * h6 and h7 take their AES-CMAC from it in one call; otherwise, and on any
 * failure of it, CMAC is computed block by block over the AES engine of
 * BtSmpInit.
 */
void BtSmpSetMacEngine(MacEngine *pMac);

// SMP crypto entry points used by the state machine (dispatch to the composed
// engines). Kept as functions so the toolbox (c1/f4/f5/f6, AES-CMAC) calls a
// stable signature regardless of which engine backs each slot.
void BtSmpCryptoAes128(BtHciDevice_t * const pDev,
					   const uint8_t Key[16], const uint8_t In[16], uint8_t Out[16]);
int  BtSmpCryptoP256KeyGen(BtHciDevice_t * const pDev, uint8_t pPubKey[64]);
int  BtSmpCryptoEcdh(BtHciDevice_t * const pDev,
					 const uint8_t pPeerPubKey[64], uint8_t pDhKey[32]);
bool BtSmpCryptoRand(uint8_t *pBuf, size_t Len);
int  BtSmpCryptoSelfTest(void);

/**
 * @brief	Platform hooks to answer the controller LE Long Term Key Request.
 *			These send HCI COMMANDS (not ACL data); the port implementation
 *			overrides them to use its own HCI command channel (e.g. the SDC
 *			sdc_hci_cmd_le_long_term_key_request_reply function).
 */
void BtSmpHciLtkReply(BtHciDevice_t * const pDev, uint16_t ConnHdl,
					  const uint8_t Ltk[16]);
void BtSmpHciLtkNegReply(BtHciDevice_t * const pDev, uint16_t ConnHdl);

/**
 * @brief	Platform hook to start link encryption as the central via HCI LE
 *			Enable Encryption. Sends an HCI COMMAND (not ACL data); the port
 *			implementation overrides it to use its own HCI command channel (e.g. the
 *			SDC sdc_hci_cmd_le_enable_encryption function). For SC, Rand and Ediv
 *			are zero.
 */
void BtSmpHciEnableEncryption(BtHciDevice_t * const pDev, uint16_t ConnHdl,
							  uint64_t Rand, uint16_t Ediv, const uint8_t Ltk[16]);

/**
 * @brief	Notify SMP that the controller produced the local P-256 key.
 *			Forwarded from BT_HCI_EVT_LE_READ_LOCAL_P256_PUBLIC_KEY_COMPLETE.
 */
void BtSmpLocalPubKeyReady(BtHciDevice_t * const pDev, uint8_t Status,
						   const uint8_t *pKeyX, const uint8_t *pKeyY);

/**
 * @brief	Notify SMP that the controller produced the DHKey.
 *			Forwarded from BT_HCI_EVT_LE_GENERATE_DHKEY_COMPLETE.
 */
void BtSmpDhKeyReady(BtHciDevice_t * const pDev, uint8_t Status,
					 const uint8_t *pDhKey);

/**
 * @brief	Notify SMP that the link encryption state changed.
 *			Forwarded from BT_HCI_EVT_ENCRYPTION_CHANGE_V1/V2. Marks the peer
 *			bSecure and, on a fresh pairing, advances to key distribution.
 */
void BtSmpEncryptionChanged(BtHciDevice_t * const pDev, uint16_t ConnHdl,
							uint8_t Status, uint8_t Enabled);

/**
 * @brief	Weak application hook: pairing completed on a link.
 *			Override to persist BtSmpKeys_t for bonding. Default does nothing.
 */
void BtSmpPairingComplete(uint16_t ConnHdl, bool Success, const BtSmpKeys_t *pKeys);

/**
 * @brief	Bond store. BtSmpBondAdd persists a key set after a successful
 *			pairing; the SMP core calls it automatically. BtSmpBondLtkLookup is
 *			used by the LTK request handler on reconnection. BtSmpBondClearAll
 *			removes all stored bonds. The default store is RAM-backed; a
 *			flash-backed port overrides BtSmpBondSave / BtSmpBondLoad /
 *			BtSmpBondErase and uses the access functions below to move records
 *			between its non-volatile storage and the generic RAM table.
 */
/**
 * @brief	Store the key set for the peer on ConnHdl.
 *
 * Answers whether the record is held. A false is a store that refused, the
 * table being full being the ordinary reason, and it means this device has no
 * bond for a peer that believes it has one: the peer will offer an LTK on
 * reconnect that this side cannot answer. The SMP core reports it through
 * BtSmpBondStoreFailed rather than swallowing it.
 *
 * @param	ConnHdl	Connection handle naming the peer.
 * @param	pKeys	Key set to store.
 *
 * @return	true if the record is stored.
 */
bool BtSmpBondAdd(uint16_t ConnHdl, const BtSmpKeys_t *pKeys);

/**
 * @brief	The bond store refused to keep the record for this link.
 *
 * Weak, and does nothing by default. The link is encrypted and usable for this
 * session, so pairing still completes; what is lost is the bond, and only the
 * application can decide what to do about it, whether that is evicting a stale
 * record with BtSmpBondErase, telling the user, or dropping the link.
 *
 * Vol 3 Part C 9.4.4.2 has bondable devices exchange and store the bonding
 * information, so a store that refuses leaves this device outside that rule
 * and the application is the only place that can put it back inside.
 *
 * @param	ConnHdl	Connection handle whose bond was not stored.
 */
void BtSmpBondStoreFailed(uint16_t ConnHdl);

bool BtSmpBondLtkLookup(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv, uint8_t Ltk[16]);

/**
 * @brief	Restore the complete stored key set for the peer on ConnHdl.
 *
 * A legacy key is matched by EDIV/Rand; an SC key (EDIV and Rand zero) by the
 * peer address on the link. On a bonded reconnect the record supplies the
 * security properties of the LTK that encrypted the link.
 *
 * @return	true when a valid record was copied to pKeys.
 */
bool BtSmpBondKeysLookup(uint16_t ConnHdl, uint64_t Rand, uint16_t Ediv, BtSmpKeys_t *pKeys);

/**
 * @brief Forget the bond for the peer currently connected on ConnHdl.
 *
 * Call from the BLE application event context. The active link keeps its
 * encryption until disconnect. Other peers and the local identity are
 * unchanged. Persistent storage runs through the normal deferred save path.
 *
 * @return true when removed from RAM, false for an unknown or unbonded peer.
 *         Wait for pending storage work before resetting the device.
 */
bool BtSmpBondDelete(uint16_t ConnHdl);

/**
 * @brief Read a saved peer address without exposing keys or requiring a link.
 *
 * Scan slots from zero to BtSmpBondSlotCount() - 1. Empty slots return false.
 * Returns the identity address when available, otherwise the address recorded
 * at pairing. Use the returned type and address with BtSmpBondDeleteSlot.
 */
bool BtSmpBondPeerGet(int Slot, uint8_t *pAddrType, uint8_t Addr[6]);

/**
 * @brief Forget a saved peer from the BLE application event context.
 *
 * The slot must still contain the selected address and type. The same
 * deferred storage and active link rules apply as for BtSmpBondDelete.
 */
bool BtSmpBondDeleteSlot(int Slot, uint8_t AddrType, const uint8_t Addr[6]);

void BtSmpBondClearAll(void);

// True if a stored bond exists for the peer on ConnHdl (matched on link address).
bool BtSmpBonded(uint16_t ConnHdl);

/**
 * @brief	Persist (BtSmpBondCccdSave) or fetch (BtSmpBondCccdGet) the CCCD set
 *			for the bonded peer on ConnHdl. Save is a no-op for unbonded peers,
 *			so CCCD stays volatile unless the client is bonded (Core spec Vol 3
 *			Part G 3.3.3.3). Get returns the entry count via handle/value arrays.
 */
void    BtSmpBondCccdSave(uint16_t ConnHdl, uint16_t CccdHdl, uint16_t Value);
uint8_t BtSmpBondCccdGet(uint16_t ConnHdl, uint16_t *pHdl, uint16_t *pValue, uint8_t Max);

/**
 * @brief	Platform persistence seam (weak, RAM-only by default).
 *
 * BtSmpBondSave   : generic layer calls this when slot Slot changes; the
 *					 platform writes the Len-byte blob at pBond to NVM.
 *                     A null pointer and zero length request deletion of Slot.
 * BtSmpBondLoad   : generic layer calls this once at BtSmpInit; the platform
 *					 reads NVM and calls BtSmpBondRestore for each saved slot.
 * BtSmpBondErase  : generic layer calls this from BtSmpBondClearAll; the
 *					 platform wipes the NVM copy.
 */
void BtSmpBondSave(int Slot, const void *pBond, size_t Len);
void BtSmpBondLoad(void);
void BtSmpBondErase(void);

/**
 * @brief	Access functions for a platform persistence store.
 *
 * BtSmpBondSlotCount  : number of slots in the table (NVM region sizing).
 * BtSmpBondRecordSize : size of one saved/loaded blob, in bytes.
 * BtSmpBondRestore    : write one loaded blob into table slot Slot. Called by a
 *					     BtSmpBondLoad override; records with bValid false are
 *					     ignored. The platform treats the blob as opaque and need
 *					     not know the record layout.
 * BtSmpBondSerialize  : build the blob for table slot Slot into pBuff. This is
 *					     the same blob BtSmpBondSave is handed, produced on demand,
 *					     so a platform that defers its write can read the slot back
 *					     when it is ready to write instead of keeping a copy of it.
 *					     Returns the number of bytes written, or 0 if Slot is empty, out of
 *					     range or pBuff is smaller than BtSmpBondRecordSize().
 */
int    BtSmpBondSlotCount(void);
size_t BtSmpBondRecordSize(void);
bool   BtSmpBondRecordSizeValid(size_t Len);
void   BtSmpBondRestore(int Slot, const void *pBond, size_t Len);
size_t BtSmpBondSerialize(int Slot, void *pBuff, size_t BuffLen);

/**
 * @brief Copy the stable peer identity stored in one bond-table slot.
 *
 * Returns only identities containing a nonzero IRK and a public or random
 * static identity address. Vendor-host ports use this to program their
 * resolving list after the generic bond store is loaded.
 */
bool BtSmpBondIdentityGet(int Slot, uint8_t *pAddrType, uint8_t Addr[6],
						 uint8_t Irk[16]);

/**
 * @brief	Get the device's stable local identity IRK.
 *
 * The same IRK is distributed to every bonded peer, so any of them can
 * resolve the resolvable private addresses this device generates from it
 * with BtSmpRpaGen. Created once from the secure RNG on first use and held
 * for the rest of the boot; a platform persists it across resets with the
 * BtSmpLocalIdSave / Serialize / Restore set below, following the same
 * defer-and-serialize-on-demand pattern as the bond hooks above.
 *
 * @param	Irk : out: the 16-byte IRK, little-endian storage order.
 *
 * @return	true when a valid IRK was copied out. false when the RNG failed
 *			and no identity exists yet.
 */
bool BtSmpLocalIrkGet(uint8_t Irk[16]);

/**
 * @brief Adopt a stable local IRK supplied by a vendor host/controller.
 *
 * The key is persisted through BtSmpLocalIdSave exactly like a locally
 * generated identity. All-zero keys are refused.
 */
bool BtSmpLocalIrkSet(const uint8_t Irk[16]);

/**
 * Local identity persistence hooks. Same division of labour as the bond
 * hooks: the platform is told that the identity changed and reads the
 * record back on demand when it is ready to write.
 *
 * BtSmpLocalIdSave       : weak notification that the identity changed. The
 *						   default does nothing (identity lives for this boot
 *						   only). A platform marks it and writes later from a
 *						   safe context, like a bond save.
 * BtSmpLocalIdSerialize  : build the versioned identity record into pBuff.
 *						   Returns the record length, or 0 when no identity
 *						   exists or pBuff is smaller than
 *						   BtSmpLocalIdRecordSize().
 * BtSmpLocalIdRestore    : validate a stored record and adopt it. Returns
 *						   true on success. Call at load time, before the first
 *						   pairing can ask for the IRK.
 */
void   BtSmpLocalIdSave(void);
size_t BtSmpLocalIdRecordSize(void);
size_t BtSmpLocalIdSerialize(void *pBuff, size_t BuffLen);
bool   BtSmpLocalIdRestore(const void *pRec, size_t Len);

/**
 * @brief	Get the local device address and type used on air.
 *
 * The device's identity address: what the Identity Address Information PDU
 * distributes, and what the SMP toolbox (c1 for legacy, f5/f6 for SC) falls
 * back to when the connection record was not stamped with the address in
 * use on air. The TYPE matters (0 = public, 1 = random): a wrong address or
 * type makes every confirm / check value mismatch and pairing fails with
 * CONFIRM_VALUE / DHKEY_CHECK. A link made over a resolvable private
 * address records that address on the connection instead; the toolbox reads
 * it from there, never from here.
 *
 * Weak default returns public, all-zero - which is almost never correct, so
 * the active implementation MUST override this. The SDC implementation reports the random
 * static address it set at init.
 *
 * @param	pType	out: address type (0 public, 1 random).
 * @param	pAddr	out: 6-byte address, little-endian as on air.
 */
void BtSmpLocalAddrGet(uint8_t *pType, uint8_t pAddr[6]);

/**
 * @brief	f4 self-test against the BLE spec worked example. Returns 0 on PASS.
 *			For bring-up verification that the on-target f4/AES-CMAC are correct.
 */
int BtSmpF4SelfTest(void);

/**
 * @brief	Legacy c1/s1 self-test against the BLE spec sample data. Returns 0
 *			on PASS. For bring-up verification of the legacy pairing crypto.
 */
int BtSmpC1S1SelfTest(void);

// Resolve a resolvable private address (6-byte BD_ADDR) against a peer IRK.
bool BtSmpRpaResolve(const uint8_t Irk[16], const uint8_t Rpa[6]);

// Generate a resolvable private address from Irk: 3 bytes of prand from the
// secure RNG with the top two bits forced to 0b01, hash from the same ah as
// BtSmpRpaResolve. Rpa is written in wire order (hash in [0..2], prand in
// [3..5]). Returns false on an RNG failure or an all-zero IRK.
bool BtSmpRpaGen(const uint8_t Irk[16], uint8_t Rpa[6]);

// ah / RPA self-test: the spec resolution sample, then a generate/resolve
// round trip with the prand bit pattern checked. Returns 0 on PASS.
int BtSmpRpaSelfTest(void);

// Compute the 8-byte signed-write MAC over pMsg (signed data || SignCounter, wire
// order) with the little-endian Csrk. Mac is written little-endian.
void BtSmpSignMac(const uint8_t Csrk[16], const uint8_t *pMsg, size_t Len, uint8_t Mac[8]);

// Verify a signed-write signature for the peer on ConnHdl. pMsg is the signed
// message (opcode || handle || value || SignCounter) in wire order; pSig is the
// 12-byte signature. Advances the stored SignCounter on success.
bool BtSmpSignVerify(uint16_t ConnHdl, const uint8_t *pMsg, size_t MsgLen, const uint8_t *pSig);

// Signed-write MAC self-test (byte-order check). Returns 0 on PASS.
int BtSmpSignSelfTest(void);

#ifdef __cplusplus
}
#endif

/** @} end group Bluetooth */

#endif // __BT_SMP_H__
