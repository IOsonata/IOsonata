/**-------------------------------------------------------------------------
@file	wifi_wpa.h

@brief	Wi-Fi WPA2-Personal key exchange for a station

@author	Hoang Nguyen Hoan
@date	Dec. 21, 2026

@license

MIT License

Copyright (c) 2026, I-SYST inc., all rights reserved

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
#ifndef __WIFI_WPA_H__
#define __WIFI_WPA_H__

#include <stdint.h>
#include <stddef.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#include "crypto/icrypto.h"

#define WIFI_WPA_ADDR_SIZE			6		//!< IEEE 802 address length
#define WIFI_WPA_PMK_SIZE			32		//!< Pairwise master key length
#define WIFI_WPA_NONCE_SIZE			32		//!< ANonce and SNonce length
#define WIFI_WPA_KEY_SIZE			16		//!< CCMP-128 and BIP-CMAC-128 key length
#define WIFI_WPA_PTK_SIZE			48		//!< KCK, KEK and temporal key
#define WIFI_WPA_SEQ_SIZE			6		//!< Receive sequence counter length
#define WIFI_WPA_RSN_SIZE			257		//!< Longest RSN element, with its two byte header
#define WIFI_WPA_KEYDATA_SIZE		512		//!< Longest EAPOL-Key data field accepted
#define WIFI_WPA_FRAME_SIZE			(99 + WIFI_WPA_KEYDATA_SIZE)	//!< Longest EAPOL-Key frame

// RSN suite types of OUI 00-0F-AC. WifiRsn_t reports a set of suites as a
// bit mask, bit number = suite type.
#define WIFI_RSN_CIPHER_CCMP		4		//!< CCMP-128
#define WIFI_RSN_CIPHER_BIP_CMAC	6		//!< BIP-CMAC-128
#define WIFI_RSN_AKM_8021X			1		//!< IEEE 802.1X
#define WIFI_RSN_AKM_PSK			2		//!< PSK
#define WIFI_RSN_AKM_PSK_SHA256		6		//!< PSK with SHA-256 key derivation
#define WIFI_RSN_AKM_SAE			8		//!< SAE

#define WIFI_RSN_CAP_MFPR			0x0040	//!< Management frame protection required
#define WIFI_RSN_CAP_MFPC			0x0080	//!< Management frame protection capable

// IEEE 802.11 reason codes reported in WifiWpaDev_t.Reason
#define WIFI_WPA_REASON_UNSPECIFIED 1
#define WIFI_WPA_REASON_IE_DIFFERS	17		//!< RSN element in message 3 differs from the beacon

/// Content of an RSN element.
typedef struct __Wifi_Rsn {
	uint32_t GroupCipher;	//!< Group data cipher suite type
	uint32_t PairwiseCiphers;	//!< Pairwise cipher suites, bit mask
	uint32_t AkmSuites;	//!< Key management suites, bit mask
	uint32_t MgmtGroupCipher;	//!< Group management cipher suite type
	uint16_t Capabilities;	//!< RSN capabilities
} WifiRsn_t;

typedef enum __Wifi_Wpa_State {
	WIFI_WPA_STATE_IDLE,	//!< No key exchange started
	WIFI_WPA_STATE_HANDSHAKE,	//!< 4-way handshake in progress
	WIFI_WPA_STATE_READY,	//!< Keys installed, data may flow
	WIFI_WPA_STATE_FAILED	//!< Key exchange failed, see Reason
} WIFI_WPA_STATE;

typedef enum __Wifi_Wpa_Key_Type {
	WIFI_WPA_KEY_PAIRWISE,	//!< CCMP temporal key of the link
	WIFI_WPA_KEY_GROUP,	//!< CCMP group key
	WIFI_WPA_KEY_IGTK	//!< BIP-CMAC-128 management group key
} WIFI_WPA_KEY_TYPE;

typedef struct __Wifi_Wpa_Dev WifiWpaDev_t;

/**
 * @brief	Send one EAPOL frame to the access point.
 *
 * The frame is complete from the EAPOL header on. The handler copies it
 * and adds the link header. The radio driver reports the transmission
 * result of this frame with WifiWpaTxDone.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	pData	: Pointer to the EAPOL frame
 * @param	Len		: Frame length in bytes
 *
 * @return	true - frame accepted for transmission
 */
typedef bool (*WifiWpaTxHandler_t)(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len);

/**
 * @brief	Install one key in the radio driver.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	Type	: Key type
 * @param	KeyId	: Key identifier, 0 pairwise, 1..3 group, 4..5 IGTK
 * @param	pKey	: Pointer to the WIFI_WPA_KEY_SIZE bytes key
 * @param	pSeq	: Pointer to the WIFI_WPA_SEQ_SIZE bytes receive sequence
 * 					  counter of the key, lowest byte first
 *
 * @return	true - key installed
 */
typedef bool (*WifiWpaKeyHandler_t)(WifiWpaDev_t * const pDev, WIFI_WPA_KEY_TYPE Type, uint8_t KeyId,
									const uint8_t *pKey, const uint8_t *pSeq);

typedef struct __Wifi_Wpa_Cfg {
	MacEngine *pMac;	//!< HMAC-SHA-1, HMAC-SHA-256 and AES-CMAC
	CipherEngine *pCipher;	//!< AES-128 ECB decryption
	RngEngine *pRng;	//!< Random source of the station nonce
	WifiWpaTxHandler_t TxHandler;	//!< Sends an EAPOL frame
	WifiWpaKeyHandler_t KeyHandler; //!< Installs a key
} WifiWpaCfg_t;

/// One association to protect. The data is used during WifiWpaStart only.
typedef struct __Wifi_Wpa_Link_Cfg {
	uint8_t StaAddr[WIFI_WPA_ADDR_SIZE];	//!< Station address
	uint8_t ApAddr[WIFI_WPA_ADDR_SIZE];	//!< Access point address (BSSID)
	const uint8_t *pSsid;	//!< Network name
	size_t SsidLen;	//!< Network name length, 1 to 32 bytes
	const char *pPassword;	//!< 8 to 63 characters passphrase or 64 hex digits PMK
	const uint8_t *pApRsn;	//!< RSN element of the access point beacon or probe response
	size_t ApRsnLen;	//!< Length of that element, with its two byte header
	bool bSha256;	//!< Key management PSK with SHA-256 instead of PSK
	bool bPmf;	//!< Management frame protection in use
	bool bPmfRequired;	//!< Station requires management frame protection
} WifiWpaLinkCfg_t;

/// Key exchange data. Zero initialized, one owner, no concurrent calls.
/// Members are private to the implementation except State, Reason, Rsn
/// and RsnLen, which the owner reads.
struct __Wifi_Wpa_Dev {
	WIFI_WPA_STATE State;	//!< Current state
	uint16_t Reason;	//!< IEEE 802.11 reason code of the failure
	uint8_t Rsn[28];	//!< Station RSN element for the association request
	uint8_t RsnLen;	//!< Length of Rsn
	MacEngine *pMac;
	CipherEngine *pCipher;
	RngEngine *pRng;
	WifiWpaTxHandler_t TxHandler;
	WifiWpaKeyHandler_t KeyHandler;
	uint8_t StaAddr[WIFI_WPA_ADDR_SIZE];
	uint8_t ApAddr[WIFI_WPA_ADDR_SIZE];
	uint8_t Pmk[WIFI_WPA_PMK_SIZE];
	uint8_t Ptk[WIFI_WPA_PTK_SIZE];	//!< Key set in use
	uint8_t Tptk[WIFI_WPA_PTK_SIZE];	//!< Key set of the handshake in progress
	uint8_t ANonce[WIFI_WPA_NONCE_SIZE];
	uint8_t SNonce[WIFI_WPA_NONCE_SIZE];
	uint8_t Replay[8];	//!< Last authenticated replay counter
	uint8_t Gtk[WIFI_WPA_KEY_SIZE];
	uint8_t GtkSeq[WIFI_WPA_SEQ_SIZE];
	uint8_t Igtk[WIFI_WPA_KEY_SIZE];
	uint8_t IgtkSeq[WIFI_WPA_SEQ_SIZE];
	uint8_t GtkId;
	uint8_t IgtkId;
	uint8_t ApRsn[WIFI_WPA_RSN_SIZE];
	uint16_t ApRsnLen;
	uint16_t FrameLen;
	bool bSha256;
	bool bPmf;
	bool bPtk;	//!< Ptk is valid
	bool bTptk;	//!< Tptk is valid, message 3 is expected
	bool bConfirm;	//!< Message 4 is waiting for its transmission result
	bool bSNonce;	//!< SNonce is valid for the handshake in progress
	bool bReplay;	//!< Replay is valid
	uint8_t Frame[WIFI_WPA_FRAME_SIZE];	//!< Frame being checked or built
};

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief	Read an RSN element.
 *
 * Fields the element leaves out take the values the standard defines for
 * them: CCMP-128 ciphers, IEEE 802.1X key management and BIP-CMAC-128.
 * Suites of another OUI are not reported.
 *
 * @param	pIe		: Pointer to the element, starting at its ID byte
 * @param	Len		: Element length with its two byte header
 * @param	pRsn	: Pointer to the result
 *
 * @return	true - element is well formed and of version 1
 */
bool WifiRsnParse(const uint8_t *pIe, size_t Len, WifiRsn_t *pRsn);

/**
 * @brief	Initialize the key exchange data.
 *
 * The engines and the handlers must stay valid while pDev is in use.
 * The engines must work synchronously.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	pCfg	: Pointer to the configuration
 *
 * @return	true - success
 */
bool WifiWpaInit(WifiWpaDev_t * const pDev, const WifiWpaCfg_t *pCfg);

/**
 * @brief	Prepare the key exchange of one association.
 *
 * Call before sending the association request. Calculates the PMK from the
 * passphrase and the network name, which takes 8192 HMAC-SHA-1 operations,
 * and builds the station RSN element in Rsn. A previous key exchange is
 * dropped.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	pLink	: Pointer to the association description
 *
 * @return	true - success, State is WIFI_WPA_STATE_HANDSHAKE
 */
bool WifiWpaStart(WifiWpaDev_t * const pDev, const WifiWpaLinkCfg_t *pLink);

/**
 * @brief	End the key exchange and erase its keys.
 *
 * Keys given to the key handler stay with the radio driver, which removes
 * them itself. State returns to WIFI_WPA_STATE_IDLE.
 *
 * @param	pDev	: Pointer to the key exchange data
 */
void WifiWpaStop(WifiWpaDev_t * const pDev);

/**
 * @brief	Process one EAPOL frame received from the access point.
 *
 * Frames that fail a check are ignored, as the standard requires. The
 * owner limits the duration of the handshake with its own timeout.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	pData	: Pointer to the frame, starting at the EAPOL header
 * @param	Len		: Frame length in bytes
 */
void WifiWpaRx(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len);

/**
 * @brief	Report the transmission result of an EAPOL frame.
 *
 * The keys of a 4-way handshake are installed when the access point has
 * acknowledged message 4. After a failed transmission the access point
 * repeats message 3 and message 4 is sent again.
 *
 * @param	pDev	: Pointer to the key exchange data
 * @param	pData	: Pointer to the frame given to the Tx handler
 * @param	Len		: Frame length in bytes
 * @param	bAcked	: true - the access point acknowledged the frame
 */
void WifiWpaTxDone(WifiWpaDev_t * const pDev, const uint8_t *pData, size_t Len, bool bAcked);

#ifdef __cplusplus
}

/// C++ wrapper of the key exchange. Same data and functions as the C interface.
class WifiWpa {
public:
	WifiWpa() : vDev{} {}
	~WifiWpa() { WifiWpaStop(&vDev); }
	WifiWpa(const WifiWpa &) = delete;
	WifiWpa &operator=(const WifiWpa &) = delete;

	bool Init(const WifiWpaCfg_t &Cfg) { return WifiWpaInit(&vDev, &Cfg); }
	bool Start(const WifiWpaLinkCfg_t &Link) { return WifiWpaStart(&vDev, &Link); }
	void Stop(void) { WifiWpaStop(&vDev); }
	void Rx(const uint8_t *pData, size_t Len) { WifiWpaRx(&vDev, pData, Len); }
	void TxDone(const uint8_t *pData, size_t Len, bool bAcked) { WifiWpaTxDone(&vDev, pData, Len, bAcked); }
	WIFI_WPA_STATE State(void) const { return vDev.State; }
	uint16_t Reason(void) const { return vDev.Reason; }
	const uint8_t *Rsn(size_t &Len) const { Len = vDev.RsnLen; return vDev.Rsn; }

private:
	WifiWpaDev_t vDev;
};

#endif

#endif // __WIFI_WPA_H__
