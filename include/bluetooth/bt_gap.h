/**-------------------------------------------------------------------------
@file	bt_gap.h

@brief	Bluetooth Generic Access Profile (GAP) definitions

Core_v5.3 - 2.1.1.7
The Generic Access Profile (GAP) block represents the base functionality common
to all Bluetooth devices such as modes and access procedures used by the
transports, protocols and application profiles. GAP services include device
discovery, connection modes, security, authentication, association models and
service discovery.

@author	Hoang Nguyen Hoan
@date	Sep. 29, 2022

@license

MIT License

Copyright (c) 2022, I-SYST inc., all rights reserved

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
#ifndef __BT_GAP_H__
#define __BT_GAP_H__

#include <stddef.h>

#include "bluetooth/bt_adv.h"
#include "bluetooth/bt_gatt.h"

/** @addtogroup Bluetooth
 * @{ */

// Assigned numbers and GAP

#define BT_GAP_DATA_TYPE_FLAGS							1		//!< Flags
#define BT_GAP_DATA_TYPE_INCOMPLETE_SRVC_UUID16			2		//!< Incomplete list of 16 bits service class UUID
#define BT_GAP_DATA_TYPE_COMPLETE_SRVC_UUID16			3		//!< Complete list of 16 bits service class UUID
#define BT_GAP_DATA_TYPE_INCOMPLETE_SRVC_UUID32			4		//!< Incomplete list of 32 bits service class UUID
#define BT_GAP_DATA_TYPE_COMPLETE_SRVC_UUID32			5		//!< Complete list of 32 bits service class UUID
#define BT_GAP_DATA_TYPE_INCOMPLETE_SRVC_UUID128		6		//!< Incomplete list of 128 bits service class UUID
#define BT_GAP_DATA_TYPE_COMPLETE_SRVC_UUID128			7		//!< Complete list of 128 bits service class UUID
#define BT_GAP_DATA_TYPE_SHORT_LOCAL_NAME				8		//!< Shortened local name
#define BT_GAP_DATA_TYPE_COMPLETE_LOCAL_NAME			9		//!< Complete local name
#define BT_GAP_DATA_TYPE_TX_PWR_LEVEL					0xA		//!< Tx power level
#define BT_GAP_DATA_TYPE_DEVICE_CLASS					0xD		//!< Class of device
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_HASH_C			0xE		//!< Simple pairing hash C
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_HASH_C192		0xE		//!< Simple pairing hash C-192
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_RANDOM_R		0xF		//!< Simple pairing randomizer R
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_RANDOM_R192		0xF		//!< Simple pairing randomizer R-192
#define BT_GAP_DATA_TYPE_DEVICE_ID						0x10	//!< Device ID
#define BT_GAP_DATA_TYPE_SECURITY_MNGR_TKVALUE			0x10	//!< Security managerTK value
#define BT_GAP_DATA_TYPE_SECURITY_MNGR_OOB_FLAGS		0x11	//!< Security manager out of band flags
#define BT_GAP_DATA_TYPE_SLAVE_CONN_INTERVAL_RANGE		0x12	//!< Slave connection interval range
#define BT_GAP_DATA_TYPE_SRVC_SOLICITATION_UUID16		0x14	//!< List of 16 bits service solicitation UUID
#define BT_GAP_DATA_TYPE_SRVC_SOLICITATION_UUID128		0x15	//!< List of 128 bits service solicitation UUID
#define BT_GAP_DATA_TYPE_SRVC_DATA						0x16	//!< Service data
#define BT_GAP_DATA_TYPE_SRVC_DATA_UUID16				0x16	//!< Service data - 16 bits UUID
#define BT_GAP_DATA_TYPE_PUBLIC_TARGET_ADDR				0x17	//!< Public target address
#define BT_GAP_DATA_TYPE_RANDOM_TARGET_ADDR				0x18	//!< Random target address
#define BT_GAP_DATA_TYPE_APPEARANCE						0x19	//!< Appearance
#define BT_GAP_DATA_TYPE_ADV_INTERVAL					0x1A	//!< Advertising interval
#define BT_GAP_DATA_TYPE_LE_DEVICE_ADDR					0x1B	//!< LE Bluetooth device address
#define BT_GAP_DATA_TYPE_LE_ROLE 						0x1C	//!< LE role
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_HASH_C256		0x1D	//!< Simple pairing hash C-256
#define BT_GAP_DATA_TYPE_SIMPLE_PAIRING_RANDOM_R256		0x1E	//!< Simple pairing randomizer R-256
#define BT_GAP_DATA_TYPE_SRVC_SOLICITATION_UUID32		0x1F	//!< List of 32 bits service solicitation UUID
#define BT_GAP_DATA_TYPE_SRVC_DATA_UUID32				0x20	//!< Service data 32 bits UUID
#define BT_GAP_DATA_TYPE_SRVC_DATA_UUID128				0x21	//!< Service data 128 bits UUID
#define BT_GAP_DATA_TYPE_LE_SECURE_CONN_CONFIRM_VAL		0x22	//!< LE secure connections confirmation value
#define BT_GAP_DATA_TYPE_LE_SECURE_CONN_RAND_VAL		0x23	//!< LE secure connections random value
#define BT_GAP_DATA_TYPE_URI							0x24	//!< URI
#define BT_GAP_DATA_TYPE_INDOOR_POSITIONING				0x25	//!< Indoor positioning
#define BT_GAP_DATA_TYPE_TRANSPORT_DISCOVERY_DATA		0x26	//!< Transport discovery data
#define BT_GAP_DATA_TYPE_LE_SUPP_FEATURES				0x27	//!< LE supported features
#define BT_GAP_DATA_TYPE_CHAN_MAP_UPDATE_IND			0x28	//!< Channel map update indication
#define BT_GAP_DATA_TYPE_PB_ADV							0x29	//!< PB-ADV	mesh profile specs section 5.2.1
#define BT_GAP_DATA_TYPE_MESH_MESSAGE					0x2A	//!< Mesh message
#define BT_GAP_DATA_TYPE_MESH_BEACON					0x2B	//!< Mesh beacon
#define BT_GAP_DATA_TYPE_BIG_INFO						0x2C	//!< BIG info
#define BT_GAP_DATA_TYPE_BROADCAST_CODE					0x2D	//!< Broadcast code
#define BT_GAP_DATA_TYPE_RESOLVABLE_SET_ID				0x2E	//!< Resolvable set identifier
#define BT_GAP_DATA_TYPE_ADV_INTERVAL_LONG				0x2F	//!< Advertising interval long
#define BT_GAP_DATA_TYPE_BROADCAST_NAME					0x30	//!< Broadcast name
#define BT_GAP_DATA_TYPE_3D_INFO_DATA					0x3D	//!< 3D synchronization profile
#define BT_GAP_DATA_TYPE_MANUF_SPECIFIC_DATA			0xFF	//!< Manufacture specific data

/// Flags or-able
#define BT_GAP_DATA_TYPE_FLAGS_LIMITED_DISCOVERABLE		(1<<0)	//!< Flag LE limited discoverable
#define BT_GAP_DATA_TYPE_FLAGS_GENERAL_DISCOVERABLE		(1<<1)	//!< Flag LE general discoverable
#define BT_GAP_DATA_TYPE_FLAGS_NO_BREDR					(1<<2)	//!< Flag BR/EDR not supported
#define BT_GAP_DATA_TYPE_FLAGS_LE_BREDR_SUPPORT			(1<<3)	//!< Flag simultaneous support LE & BR/EDR

/// GAP roles or-able
#define	BT_GAP_ROLE_BROADCASTER							(1<<0)	//!< Optimize for transmitter, no connection support. Use advertising to broadcast data
#define	BT_GAP_ROLE_OBSERVER							(1<<1)	//!< Optimized for receiver, no connection support.
#define	BT_GAP_ROLE_PERIPHERAL							(1<<2)	//!< Optimized for device that supports a single connection
#define	BT_GAP_ROLE_CENTRAL								(1<<3)	//!< The initiator for all connection with devices. Support multiple connections.

/// Per-link LL role, HCI encoding (Core Vol 4 Part E 7.7.65.10). This is the
/// LOCAL device's role on one connection, stored in the peer record's
/// Conn.Role. Not the same thing as the BT_GAP_ROLE_* configuration bitmask
/// above, which describes what the application is set up to do overall and is
/// stored only in the local device record.
#define BT_CONN_ROLE_CENTRAL							0		//!< This device is the central on the link
#define BT_CONN_ROLE_PERIPHERAL							1		//!< This device is the peripheral on the link
#define BT_CONN_ROLE_UNKNOWN							0xFF	//!< No peer record / role not recorded

#define BT_GAP_IO_CAPABILITY_DISPLAY_ONLY				0
#define BT_GAP_IO_CAPABILITY_DISPLAY_YES_NO				1
#define BT_GAP_IO_CAPABILITY_KEYBOARD_ONLY				2
#define BT_GAP_IO_CAPABILITY_NONE						3
#define BT_GAP_IO_CAPABILITY_KEYBOARD_DISPLAY			4

#define	BT_GAP_SECTYPE_NONE								0	//!< open, no security
#define	BT_GAP_SECTYPE_STATICKEY_NO_MITM				1	//!< Bonding static pass key without Man In The Middle
#define	BT_GAP_SECTYPE_STATICKEY_MITM					2	//!< Bonding static pass key with MITM
#define	BT_GAP_SECTYPE_LESC_MITM						3	//!< LE secure encryption
#define	BT_GAP_SECTYPE_SIGNED_NO_MITM					4	//!< AES signed encryption without MITM
#define	BT_GAP_SECTYPE_SIGNED_MITM						5	//!< AES signed encryption with MITM

#define BT_GAP_PHY_1MBITS								(1<<0)
#define BT_GAP_PHY_2MBITS								(1<<1)
#define BT_GAP_PHY_CODED								(1<<2)

/// PHY_Options of LE Set PHY, Core Vol 4 Part E 7.8.49. Only read when the
/// coded PHY is among the transmit PHYs; the controller ignores it otherwise.
/// A prefer value lets the controller answer with the other coding, a require
/// value does not.
#define BT_GAP_PHY_OPT_NONE								0
#define BT_GAP_PHY_OPT_PREFER_S2						1
#define BT_GAP_PHY_OPT_PREFER_S8						2
#define BT_GAP_PHY_OPT_REQUIRE_S2						3
#define BT_GAP_PHY_OPT_REQUIRE_S8						4
#define BT_GAP_PHY_OPT_MAX								4

/// Every PHY bit LE Set PHY defines. A mask with anything else set is refused
/// before the command goes out.
#define BT_GAP_PHY_ALL									(BT_GAP_PHY_1MBITS | \
														 BT_GAP_PHY_2MBITS | \
														 BT_GAP_PHY_CODED)

/// Data length range of LE Set Data Length, Core Vol 4 Part E 7.8.33.
#define BT_GAP_DATA_LEN_OCTETS_MIN						0x001B
#define BT_GAP_DATA_LEN_OCTETS_MAX						0x00FB
#define BT_GAP_DATA_LEN_TIME_MIN						0x0148
#define BT_GAP_DATA_LEN_TIME_MAX						0x4290

#define BT_GAP_CONN_SLAVE_LATENCY						0 		//!< Slave latency.
#define BT_GAP_CONN_SUP_TIMEOUT							4000	//!< Connection supervisory timeout (4 seconds), in msec.

#define BT_GAP_SCAN_INTERVAL							100	//!< Determines scan interval in millisecond.
#define BT_GAP_SCAN_WINDOW								100	//!< Determines scan window in millisecond.
#define BT_GAP_SCAN_TIMEOUT								0	//!< Timeout when scanning. 0x0000 disables timeout.

#define BT_GAP_SCAN_BUFFER_SIZE_DEFAULT					(256*4)

#ifndef BT_GATT_CCCD_STATE_MAX
#define BT_GATT_CCCD_STATE_MAX						8
#endif

typedef struct __Bt_Gatt_Cccd_State {
	uint16_t Hdl;				//!< CCCD attribute handle
	uint16_t Value;				//!< Per-peer CCCD value for Hdl
} BtGattCccdState_t;

/// Largest LE GATT Security Levels value this stack stores, Core 5.4 Vol 3
/// Part C 12.7. The value is a sequence of two octet Security Level
/// Requirements; four of them covers both security modes with room to spare,
/// and the spec allows at most one instance of the characteristic.
#define BT_GAP_SEC_LEVELS_MAX_LEN			8

/// Encrypted Data Key Material, Core 5.4 Vol 3 Part C 12.6.
#define BT_GAP_EAD_SESSION_KEY_LEN			16
#define BT_GAP_EAD_IV_LEN					8
#define BT_GAP_EAD_KEY_MATERIAL_LEN			(BT_GAP_EAD_SESSION_KEY_LEN + BT_GAP_EAD_IV_LEN)

typedef bool (*BtGapEadKeyAuthorizeCb_t)(uint16_t ConnHdl);

typedef enum __Bt_Gap_SecType {
	BTGAP_SECTYPE_NONE = BT_GAP_SECTYPE_NONE,
	BTGAP_SECTYPE_STATICKEY_NO_MITM = BT_GAP_SECTYPE_STATICKEY_NO_MITM,
	BTGAP_SECTYPE_STATICKEY_MITM = BT_GAP_SECTYPE_STATICKEY_MITM,
	BTGAP_SECTYPE_LESC_MITM = BT_GAP_SECTYPE_LESC_MITM,
	BTGAP_SECTYPE_SIGNED_NO_MITM = BT_GAP_SECTYPE_SIGNED_NO_MITM,
	BTGAP_SECTYPE_SIGNED_MITM = BT_GAP_SECTYPE_SIGNED_MITM
} BTGAP_SECTYPE;

#pragma pack(push, 4)

typedef struct __Bt_Gap_Peer_Address {
	uint8_t Type;				//!< Address type
	uint8_t Addr[6];			//!< Address
} BtGapPeerAddr_t;

typedef struct __Bt_Gap_Conn_Params {
	float IntervalMin;			//!< Min connection interval in ms
	float IntervalMax;			//!< Max connection interval in ms
	uint16_t Latency;			//!< Peripheral latency
	uint16_t Timeout;			//!< Supervision timeout in ms (converted to the HCI 10 ms unit in BtGapConnect)
} BtGapConnParams_t;

// Per-connection (per-link) state. This is the canonical link record and
// the BASE that BtDevice_t embeds as its first member (see bt_dev.h): the
// high layer owns the storage and passes &pPeer->Conn down to GATT/GAP code
// that needs link context. The low layer operates on the pointer it is
// handed; it never owns a pool nor looks up by handle.
// Generic link security level. Values follow the spec security-level numbering
// (LE security mode 1): spec Level 1 (no security) is represented as NONE here
// so a zero-initialised connection reads as unsecured. SC-vs-legacy and bonded
// are carried in Flags, not the level: an SC Just Works link is ENC_UNAUTH with
// FLAG_SC set, not LESC_AUTH (which is SC plus MITM).
typedef enum __Bt_Gap_Sec_Level {
	BT_GAP_SEC_LEVEL_NONE		= 0,	//!< No security (unencrypted)
	BT_GAP_SEC_LEVEL_ENC_UNAUTH	= 2,	//!< Encrypted, unauthenticated (Just Works)
	BT_GAP_SEC_LEVEL_ENC_AUTH	= 3,	//!< Encrypted, authenticated (MITM)
	BT_GAP_SEC_LEVEL_LESC_AUTH	= 4		//!< LE Secure Connections, authenticated (MITM)
} BtGapSecLevel_t;

#define BT_GAP_SEC_FLAG_BONDED		(1UL << 0)	//!< A stored bond exists for the peer
#define BT_GAP_SEC_FLAG_SC			(1UL << 1)	//!< Key produced by LE Secure Connections
#define BT_GAP_SEC_FLAG_SIGNED		(1UL << 2)	//!< A CSRK is available for signed writes

// Generic per-connection security state. Produced by the security layer (SMP on
// a host-side build, the vendor stack mapped through BtGapConnSecGet otherwise)
// and consumed by the ATT permission checks. Replaces ad-hoc per-link flags.
typedef struct __Bt_Conn_Sec {
	uint8_t Level;		//!< BtGapSecLevel_t
	uint8_t KeySize;	//!< Encryption key size in bytes, 0 when not encrypted
	uint8_t Flags;		//!< BT_GAP_SEC_FLAG_* bitfield
} BtConnSec_t;

typedef struct __Bt_Gap_Connection {
	uint16_t Hdl;				//!< Connection handle (BT_ATT_HANDLE_INVALID when slot is free)
	uint8_t Role;				//!< On a peer record: this device's LL role on the
								//!< link, BT_CONN_ROLE_* (HCI encoding). On the
								//!< local device record: the BT_GAP_ROLE_* config
								//!< bitmask (a different meaning, see bt_dev.h).
	uint8_t PeerAddrType;		//!< Peer address type
	uint8_t PeerAddr[6];		//!< Peer BD_ADDR
	uint8_t OwnAddrType;		//!< Own address type in use on this link
	uint8_t OwnAddr[6];			//!< Own BD_ADDR as the peer saw it when the link was
								//!< created (all zero when not stamped; the SMP
								//!< toolbox then falls back to BtSmpLocalAddrGet)
	uint16_t MaxMtu;			//!< Negotiated ATT MTU for this link
	uint8_t *pLongWrBuff;		//!< Per-link long-write reassembly buffer (NULL if none)
	uint16_t LongWrBuffSize;	//!< Size of pLongWrBuff in bytes
	uint16_t LongWrLen;			//!< Bytes currently queued in pLongWrBuff (prepare-write queue fill)
	bool bIndCfmPending;		//!< An indication is awaiting the peer's Handle Value Confirmation
	uint32_t IndCfmTime;		//!< BtGattMsTick() value when the outstanding indication was sent (for the 30s transaction timeout)
	uint8_t NbCccd;				//!< Number of active per-peer CCCD states
	BtGattCccdState_t Cccd[BT_GATT_CCCD_STATE_MAX];	//!< Per-peer CCCD values keyed by CCCD handle
	BtConnSec_t Sec;			//!< Live link security state (produced by the security layer)
} BtGapConnection_t;

typedef enum __Bt_Scan_Type {
	BTSCAN_TYPE_PASSIVE,		//!< without scan/response data
	BTSCAN_TYPE_PASSIVE_EXT,		//!< without scan/response data
	BTSCAN_TYPE_ACTIVE			//!< with scan/response data
} BTSCAN_TYPE;

/// Scan options, BtGapScanCfg_t.Options
#define BTSCAN_OPT_DUPLICATE_FILTER			(1<<0)	//!< Controller drops repeated reports from the same advertiser.
													//!< Not set, every received packet is reported.
													//!< SoftDevice ports have no duplicate filter and ignore it

typedef struct __Bt_Gap_Scan_Param {
	uint8_t Phy;				//!< PHY to scan
	BTADDR_TYPE OwnAddrType;
	uint32_t Interval;			//!< Scan interval in msec
	uint32_t Duration;			//!< Scan window in msec
	uint32_t Timeout;			//!< Scan timeout in sec
} BtGapScanParam_t;

typedef struct __Bt_Gap_Scan_Cfg {
	BTSCAN_TYPE Type;			//!< Scan type
	BtGapScanParam_t Param;		//!< Scan parameters
	uint8_t BaseUid[16];		//!< Base UUID to look for
	uint16_t ServUid;			//!< Service Uid to look for
	uint32_t Options;			//!< Orable BTSCAN_OPT_...
} BtGapScanCfg_t;

typedef struct __Bt_Gap_Config {
	uint8_t Role;				//!< Orable GAP role
	uint32_t SecType;			//!< Security type
	uint32_t AdvInterval;		//!< Advertisement interval in msec
	uint32_t AdvTimeout;		//!< Advertisement timeout in msec
	float ConnIntervalMin;		//!< Min connection interval in msec
	float ConnIntervalMax;		//!< Max connection interval in msec
	uint16_t SlaveLatency;		//!< Slave latency
	uint16_t SupTimeout;		//!< Connection supervisory timeout
} BtGapCfg_t;

#pragma pack(pop)

#ifdef __cplusplus
extern "C" {
#endif

// Read the current security state of ConnHdl into *pSec. Returns false when the
// connection is unknown. Implemented by the generic host over the connection
// store; an arch port overrides it only when the vendor stack owns the security
// database (it then maps the vendor state into BtConnSec_t).
bool BtGapConnSecGet(uint16_t ConnHdl, BtConnSec_t *pSec);

/**
 * @brief	Set the LE GATT Security Levels characteristic value
 *
 * Core 5.4 Vol 3 Part C 12.7. pReq is a sequence of Security Level
 * Requirements, each a Security Mode octet followed by a Security Level
 * octet, written as the numbers used in their definitions: mode 1 level 4 is
 * 0x01 0x04.
 *
 * Meeting any one of the requirements listed for a mode is sufficient, so
 * listing several is a weaker statement than listing one, not a stronger one.
 *
 * BtGapInit fills this from the configured security type. Override it when
 * the stack refuses legacy pairing, since the default answers mode 1 level 3
 * for an authenticated configuration and level 3 tells a client that
 * authenticated legacy pairing is enough.
 *
 * The value has to be static during a connection. The setter therefore
 * refuses the update while any peer is connected; configure it before the
 * first connection rather than in response to one.
 *
 * @param	pReq	: Security Level Requirements, two octets each
 * @param	Len		: Length in octets, even, 2 to BT_GAP_SEC_LEVELS_MAX_LEN
 *
 * @return	true on success
 */
bool BtGapSecLevelsSet(const uint8_t *pReq, size_t Len);

/**
 * @brief	Set or clear the Encrypted Data Key Material characteristic
 *
 * Core 5.4 Vol 3 Part C 12.6. The characteristic value is exactly 24 octets:
 * the 16-octet Session Key followed by the 8-octet Initialization Vector.
 * Passing both pointers as null clears the value. Passing only one null is
 * invalid.
 *
 * This function stages the value before GAP registration and also updates an
 * already-registered generic GATT server. Applications using the Core GAP
 * key-distribution procedure should configure it from the same BtEadKey_t used
 * for advertising. It is intentionally separate from BtAdvEadKeySet because a
 * profile may distribute EAD key material by another standardized mechanism.
 *
 * Clearing wipes the 24-octet value and disables authorization; the fixed-size
 * characteristic remains present. After peripheral initialization, false means
 * the selected GATT backend does not expose this optional GAP characteristic or
 * the value update failed.
 *
 * @param	pSessionKey	: 16-octet Session Key, or null when clearing
 * @param	pIv			: 8-octet Initialization Vector, or null when clearing
 *
 * @return	true on success
 */
bool BtGapEadKeyMaterialSet(const uint8_t *pSessionKey, const uint8_t *pIv);

/**
 * @brief	Set application authorization for reading EAD key material
 *
 * The key characteristic is always read-authenticated. It is additionally
 * authorization protected and fails closed until this callback accepts the
 * connection. Set null to revoke application authorization.
 */
void BtGapEadKeyAuthorizeSet(BtGapEadKeyAuthorizeCb_t Callback);


/**
 * @brief	Ask for a PHY change on an established link
 *
 * Issues LE Set PHY, Core Vol 4 Part E 7.8.49. TxPhys and RxPhys are
 * BT_GAP_PHY_* masks naming every PHY the local device will accept in that
 * direction; zero means no preference, which the command encodes in
 * ALL_PHYS rather than in the mask.
 *
 * The peer has a say, so a true return means the request went out, not that
 * the link changed PHY. The result arrives as an LE PHY Update Complete event
 * and can be read with BtGapReadPhy afterwards.
 *
 * PhyOptions is a BT_GAP_PHY_OPT_* value and only matters when the coded PHY
 * is in TxPhys.
 *
 * @param	ConnHdl		: Connection handle
 * @param	TxPhys		: Acceptable transmit PHYs, 0 for no preference
 * @param	RxPhys		: Acceptable receive PHYs, 0 for no preference
 * @param	PhyOptions	: BT_GAP_PHY_OPT_* coding preference
 *
 * @return	true when the controller accepted the request
 */
bool BtGapSetPhy(uint16_t ConnHdl, uint8_t TxPhys, uint8_t RxPhys,
				 uint16_t PhyOptions);

/**
 * @brief	Read the PHY a link is using
 *
 * Issues LE Read PHY, Core Vol 4 Part E 7.8.47. Each output is a BT_GAP_PHY_*
 * mask with one bit set.
 *
 * @param	ConnHdl	: Connection handle
 * @param	pTxPhy	: Receives the transmit PHY
 * @param	pRxPhy	: Receives the receive PHY
 *
 * @return	true on success
 */
bool BtGapReadPhy(uint16_t ConnHdl, uint8_t *pTxPhy, uint8_t *pRxPhy);

/**
 * @brief	Ask for the link layer data length of a link
 *
 * Issues LE Set Data Length, Core Vol 4 Part E 7.8.33. Both values are
 * suggestions the controller uses in the Data Length Update procedure, so an
 * accepted command changes what is asked for, not what the link ends up
 * using. The peer answers with what it will take.
 *
 * @param	ConnHdl		: Connection handle
 * @param	TxOctets	: Suggested payload octets, 0x1B to 0xFB
 * @param	TxTime		: Suggested packet time in microseconds, 0x148 to 0x4290
 *
 * @return	true when the controller accepted the request
 */
bool BtGapSetDataLength(uint16_t ConnHdl, uint16_t TxOctets, uint16_t TxTime);

// Record the security state of ConnHdl. Called by the security layer when
// pairing or encryption completes or is lost.
void BtGapConnSecSet(uint16_t ConnHdl, const BtConnSec_t *pSec);

// Initialise the GAP layer: registers the GAP and GATT services for the
// peripheral role and configures GAP for peripheral/central per pCfg->Role.
// Per-link connection state is owned by bt_peer (see BtPeerInit), not here.
/**
 * @brief	Register the GAP and GATT services and apply the configuration.
 *
 * @param	pCfg	GAP configuration.
 *
 * @return	true when the services registered. False leaves the attribute
 * 			table without the entries a client reads, so a caller must not go
 * 			on to advertise.
 */
bool BtGapInit(const BtGapCfg_t *pCfg);
void BtGapParamInit(const BtGapCfg_t *pCfg);
void BtGapServiceInit(void);//BtGattSrvc_t * const pSrvc);
void BtGapSetDevName(const char *pName);
void BtGapSetAppearance(uint16_t Val);
void BtGapSetPreferedConnParam(BtGattPreferedConnParams_t *pVal);
/**
 * @brief Start an outgoing connection using the configured scan parameters.
 *
 * On the HCI host, Param.Timeout from BtGapScanInit bounds initiation in
 * seconds (0: unlimited). This uses BtGattMsTick and BtAppCheckStatus; provide
 * a running clock and regular status checks as for GATT timeouts. A pending
 * attempt, including cancellation awaiting its terminal event, rejects another
 * request. Completion uses the existing connected/connect-failed callbacks.
 * pConnParam->Timeout is the established link's supervision timeout in ms.
 */
bool BtGapConnect(BtGapPeerAddr_t * const pPeerAddr, BtGapConnParams_t * const pConnParam);
bool BtGapScanInit(BtGapScanCfg_t * const pCfg);
bool BtGapScanStart(uint8_t * const pBuff, uint16_t Len);
bool BtGapScanNext(uint8_t * const pBuff, uint16_t Len);
void BtGapScanStop(void);

#ifdef __cplusplus
}
#endif

/** @} */

#endif // __BT_GAP_H__
