/**-------------------------------------------------------------------------
@file	bt_gatt_nrf52.cpp

@brief	Implement Bluetooth GATT service and characteristic with nRF5_SDK

Implementation allow the creation of generic custom Bluetooth Smart service
with multiple user defined characteristics.

This implementation is to be used with Nordic SDK

@author	Hoang Nguyen Hoan
@date	Mar. 25, 2014

@license

MIT License

Copyright (c) 2014-2020 I-SYST inc. All rights reserved.

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is furnished
to do so, subject to the following conditions:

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
#include <stdint.h>
#include <string.h>

#include "nordic_common.h"
#include "app_error.h"
#include "ble_srv_common.h"

#include "bluetooth/bt_gatt.h"
#include "bluetooth/bt_dev.h"
#include "bluetooth/bt_peer.h"
#include "bluetooth/bt_app.h"

#pragma pack(push, 1)
typedef enum {
	BTSRVC_SECTYPE_NONE,
	BTSRVC_SECTYPE_STATICKEY_NO_MITM,
	BTSRVC_SECTYPE_STATICKEY_MITM,
	BTSRVC_SECTYPE_LESC_MITM,
	BTSRVC_SECTYPE_SIGNED_NO_MITM,
	BTSRVC_SECTYPE_SIGNED_MITM,
} BTSRVC_SECTYPE;

typedef struct {
	uint16_t Handle;
	uint16_t Offset;
	uint16_t Len;
} GATLWRHDR;
#pragma pack(pop)

#ifndef BT_GATT_LONG_WRITE_RECORD_MAX
#define BT_GATT_LONG_WRITE_RECORD_MAX	32
#endif

// Handle of a record that holds no value. It takes the place of the header
// of a fragment that was joined to the one before it.
#define BT_GATT_LONG_WRITE_FILL_HDL		0xFFFF

static uint8_t s_EmptyValue;

static bool BtGattNrf52ValueLenValid(const BtDevice_t *pConn, size_t Len)
{
	if (pConn == nullptr)
	{
		return false;
	}

	uint16_t mtu = pConn->Conn.MaxMtu >= BT_ATT_MTU_MIN ?
			pConn->Conn.MaxMtu : BT_ATT_MTU_MIN;
	return Len <= (size_t)mtu - 3U;
}

bool BtGattCharNotify(uint16_t ConnHdl, BtGattChar_t *pChar,
						  void * const pVal, size_t Len)
{
	if (pChar == nullptr || ConnHdl == BLE_CONN_HANDLE_INVALID ||
		(Len > 0 && pVal == nullptr) || Len > UINT16_MAX ||
		Len > pChar->MaxDataLen || pChar->ValHdl == BT_ATT_HANDLE_INVALID)
	{
		return false;
	}

	BtDevice_t *pConn = BtPeerFindByHdl(ConnHdl);
	if (!BtGattNrf52ValueLenValid(pConn, Len))
	{
		return false;
	}

	ble_gatts_hvx_params_t params;
	memset(&params, 0, sizeof(params));
	params.type = BLE_GATT_HVX_NOTIFICATION;
	params.handle = pChar->ValHdl;
	params.p_data = Len > 0 ? (uint8_t *)pVal : &s_EmptyValue;
	uint16_t len = (uint16_t)Len;
	params.p_len = &len;

	if (!BtGattTxPendingAdd(ConnHdl, pChar))
	{
		return false;
	}

	uint32_t err = sd_ble_gatts_hvx(ConnHdl, &params);
	if (err == NRF_SUCCESS && len == Len)
	{
		return true;
	}

	BtGattTxPendRelease(ConnHdl);
	return false;
}

bool BtGattCharIndicate(uint16_t ConnHdl, BtGattChar_t *pChar,
							void * const pVal, size_t Len)
{
	if (pChar == nullptr || ConnHdl == BLE_CONN_HANDLE_INVALID ||
		(Len > 0 && pVal == nullptr) || Len > UINT16_MAX ||
		Len > pChar->MaxDataLen || pChar->ValHdl == BT_ATT_HANDLE_INVALID)
	{
		return false;
	}

	BtDevice_t *pConn = BtPeerFindByHdl(ConnHdl);
	if (!BtGattNrf52ValueLenValid(pConn, Len) || pConn->Conn.bIndCfmPending)
	{
		return false;
	}

	ble_gatts_hvx_params_t params;
	memset(&params, 0, sizeof(params));
	params.type = BLE_GATT_HVX_INDICATION;
	params.handle = pChar->ValHdl;
	params.p_data = Len > 0 ? (uint8_t *)pVal : &s_EmptyValue;
	uint16_t len = (uint16_t)Len;
	params.p_len = &len;

	uint32_t err = sd_ble_gatts_hvx(ConnHdl, &params);
	if (err != NRF_SUCCESS || len != Len)
	{
		return false;
	}

	pConn->Conn.bIndCfmPending = true;
	pConn->Conn.IndCfmTime = BtGattMsTick();
	pConn->pIndChar = pChar;
	return true;
}

bool BtGattCharSetValue(BtGattChar_t *pChar, void * const pVal, size_t Len)
{
	if (pChar == nullptr || (Len > 0 && pVal == nullptr) ||
		Len > UINT16_MAX || Len > pChar->MaxDataLen ||
		pChar->ValHdl == BT_ATT_HANDLE_INVALID)
	{
		return false;
	}

	ble_gatts_value_t value;
	memset(&value, 0, sizeof(value));
	value.offset = 0;
	value.len = (uint16_t)Len;
	value.p_value = Len > 0 ? (uint8_t *)pVal : &s_EmptyValue;

	return sd_ble_gatts_value_set(BLE_CONN_HANDLE_INVALID,
			pChar->ValHdl, &value) == NRF_SUCCESS;
}

void BtGattSrvcDisconnected(BtGattSrvc_t *pSrvc)
{
	(void)pSrvc;
}

static void LongWrReverse(uint8_t *pBuff, uint16_t From, uint16_t To)
{
	while (From + 1 < To)
	{
		To--;
		uint8_t t = pBuff[From];
		pBuff[From] = pBuff[To];
		pBuff[To] = t;
		From++;
	}
}

// Join the fragments of one attribute inside the prepared write queue.
//
// The queue is a list of records, each a GATLWRHDR followed by its data. The
// fragments of Handle are brought next to each other and their data made
// contiguous, in the queue itself, so no other buffer is needed. The queue
// stays a valid list: the first record of Handle then holds the whole value
// and each joined fragment leaves a record without data in its place. The
// records of the other attributes keep their content and order.
//
// @param	pBuff	: The queue
// @param	BuffSize: Size of the queue in bytes
// @param	Handle	: Attribute to gather
// @param	ppData	: Returns the pointer to the value, inside the queue
// @param	pOffset	: Returns the offset of the value in the attribute
// @param	pLen	: Returns the length of the value
//
// @return	true - a value for Handle was found
static bool GatherLongWrBuff(uint8_t *pBuff, uint16_t BuffSize,
							 uint16_t Handle, uint8_t **ppData,
							 uint16_t *pOffset, uint16_t *pLen)
{
	if (pBuff == nullptr || ppData == nullptr || pOffset == nullptr ||
		pLen == nullptr || BuffSize < sizeof(GATLWRHDR))
	{
		return false;
	}

	uint16_t used = 0;
	uint16_t count = 0;
	bool terminated = false;

	while ((uint32_t)used + sizeof(GATLWRHDR) <= BuffSize)
	{
		GATLWRHDR hdr;
		memcpy(&hdr, pBuff + used, sizeof(hdr));
		if (hdr.Handle == 0 && hdr.Offset == 0 && hdr.Len == 0)
		{
			terminated = true;
			break;
		}

		if (count >= BT_GATT_LONG_WRITE_RECORD_MAX ||
			(uint32_t)hdr.Len >
				(uint32_t)BuffSize - used - sizeof(GATLWRHDR))
		{
			return false;
		}

		count++;
		used = (uint16_t)(used + sizeof(GATLWRHDR) + hdr.Len);
	}

	if (!terminated && used != BuffSize)
	{
		return false;
	}

	// The fragments must follow each other in the attribute. Checked before
	// anything is moved.
	bool found = false;
	uint16_t first = 0;
	uint16_t firstOffset = 0;
	uint16_t total = 0;
	uint16_t cur = 0;

	while (cur < used)
	{
		GATLWRHDR hdr;
		memcpy(&hdr, pBuff + cur, sizeof(hdr));
		if (hdr.Handle == Handle)
		{
			if (!found)
			{
				found = true;
				first = cur;
				firstOffset = hdr.Offset;
			}
			else if ((uint32_t)firstOffset + total != hdr.Offset)
			{
				return false;
			}
			total = (uint16_t)(total + hdr.Len);
		}
		cur = (uint16_t)(cur + sizeof(GATLWRHDR) + hdr.Len);
	}

	if (!found)
	{
		return false;
	}

	GATLWRHDR hdr;
	memcpy(&hdr, pBuff + first, sizeof(hdr));

	// End of the joined value
	uint16_t end = (uint16_t)(first + sizeof(GATLWRHDR) + hdr.Len);

	cur = end;
	while (cur < used)
	{
		memcpy(&hdr, pBuff + cur, sizeof(hdr));
		uint16_t next = (uint16_t)(cur + sizeof(GATLWRHDR) + hdr.Len);

		if (hdr.Handle == Handle)
		{
			if (cur != end)
			{
				// Bring the fragment right after the joined value. The
				// records in between move up as they are.
				LongWrReverse(pBuff, end, cur);
				LongWrReverse(pBuff, cur, next);
				LongWrReverse(pBuff, end, next);
			}

			// Data over its own header, then a record without data in the
			// room the header took
			memmove(pBuff + end, pBuff + end + sizeof(GATLWRHDR), hdr.Len);
			end = (uint16_t)(end + hdr.Len);

			GATLWRHDR fill = { BT_GATT_LONG_WRITE_FILL_HDL, 0, 0 };
			memcpy(pBuff + end, &fill, sizeof(fill));
		}
		cur = next;
	}

	memcpy(&hdr, pBuff + first, sizeof(hdr));
	hdr.Len = total;
	memcpy(pBuff + first, &hdr, sizeof(hdr));

	*ppData = pBuff + first + sizeof(GATLWRHDR);
	*pOffset = firstOffset;
	*pLen = total;
	return true;
}

void BtGattSrvcEvtHandler(BtGattSrvc_t * const pSrvc, uint32_t Evt,
							  void * const pCtx)
{
	(void)Evt;
	if (pSrvc == nullptr || pCtx == nullptr)
	{
		return;
	}

	ble_evt_t *pBleEvt = (ble_evt_t *)pCtx;
	switch (pBleEvt->header.evt_id)
	{
		case BLE_GAP_EVT_DISCONNECTED:
			BtGattCccdClear(pBleEvt->evt.gap_evt.conn_handle);
			break;

		case BLE_GATTS_EVT_WRITE:
		{
			ble_gatts_evt_write_t *pWrite =
				&pBleEvt->evt.gatts_evt.params.write;
			uint16_t connHdl = pBleEvt->evt.gatts_evt.conn_handle;

			if (pWrite->op == BLE_GATTS_OP_EXEC_WRITE_REQ_NOW)
			{
				BtDevice_t *pConn = BtPeerFindByHdl(connHdl);
				uint8_t *pQueue = pConn != nullptr ?
					pConn->Conn.pLongWrBuff : nullptr;
				uint16_t queueSize = pConn != nullptr ?
					pConn->Conn.LongWrBuffSize : 0;

				for (int i = 0; i < pSrvc->NbChar; i++)
				{
					BtGattChar_t *pChar = &pSrvc->pCharArray[i];
					if ((pChar->WrConnCB == nullptr && pChar->WrCB == nullptr) ||
						pQueue == nullptr)
					{
						continue;
					}

					uint8_t *pData = nullptr;
					uint16_t offset = 0;
					uint16_t len = 0;
					if (GatherLongWrBuff(pQueue, queueSize, pChar->ValHdl,
							&pData, &offset, &len))
					{
						if (pChar->WrConnCB != nullptr)
						{
							pChar->WrConnCB(connHdl, pChar, pData,
								offset, len);
						}
						else
						{
							pChar->WrCB(pChar, pData, offset, len);
						}
					}
				}
				break;
			}

			for (int i = 0; i < pSrvc->NbChar; i++)
			{
				BtGattChar_t *pChar = &pSrvc->pCharArray[i];
				if (pWrite->handle == pChar->CccdHdl && pWrite->len == 2)
				{
					uint16_t cccd = (uint16_t)(pWrite->data[0] |
						((uint16_t)pWrite->data[1] << 8));
					(void)BtGattCccdSet(connHdl, pChar->CccdHdl, cccd);
					break;
				}

				if (pWrite->handle == pChar->ValHdl)
				{
					if (pChar->WrConnCB != nullptr)
					{
						pChar->WrConnCB(connHdl, pChar, pWrite->data,
							pWrite->offset, pWrite->len);
					}
					else if (pChar->WrCB != nullptr)
					{
						pChar->WrCB(pChar, pWrite->data, pWrite->offset,
							pWrite->len);
					}
					break;
				}
			}
			break;
		}

		case BLE_GATTS_EVT_RW_AUTHORIZE_REQUEST:
			break;

#if (NRF_SD_BLE_API_VERSION > 3)
		case BLE_GATTS_EVT_HVN_TX_COMPLETE:
#else
		case BLE_EVT_TX_COMPLETE:
#endif
			break;

		default:
			break;
	}
}

static void BtSrvcEncSec(ble_gap_conn_sec_mode_t *pSecMode,
						 BTSRVC_SECTYPE SecType)
{
	switch (SecType)
	{
		case BTSRVC_SECTYPE_STATICKEY_NO_MITM:
			BLE_GAP_CONN_SEC_MODE_SET_ENC_NO_MITM(pSecMode);
			break;
		case BTSRVC_SECTYPE_STATICKEY_MITM:
			BLE_GAP_CONN_SEC_MODE_SET_ENC_WITH_MITM(pSecMode);
			break;
		case BTSRVC_SECTYPE_LESC_MITM:
			BLE_GAP_CONN_SEC_MODE_SET_LESC_ENC_WITH_MITM(pSecMode);
			break;
		case BTSRVC_SECTYPE_SIGNED_NO_MITM:
			BLE_GAP_CONN_SEC_MODE_SET_SIGNED_NO_MITM(pSecMode);
			break;
		case BTSRVC_SECTYPE_SIGNED_MITM:
			BLE_GAP_CONN_SEC_MODE_SET_SIGNED_WITH_MITM(pSecMode);
			break;
		case BTSRVC_SECTYPE_NONE:
		default:
			BLE_GAP_CONN_SEC_MODE_SET_OPEN(pSecMode);
			break;
	}
}

static uint32_t BtGattCharAdd(BtGattSrvc_t *pSrvc, BtGattChar_t *pChar,
									 BTSRVC_SECTYPE SecType,
									 uint8_t SoftDeviceUuidType)
{
	ble_gatts_char_md_t charMd;
	ble_gatts_attr_md_t cccdMd;
	ble_gatts_attr_md_t attrMd;
	ble_gatts_attr_t attrValue;
	ble_uuid_t uuid;

	// This native backend does not yet translate application authorization
	// callbacks into vendor read/write authorization events. Refuse such a
	// declaration rather than expose it without the requested policy.
	if (pChar->AuthorizeCB != nullptr)
	{
		return NRF_ERROR_NOT_SUPPORTED;
	}

	memset(&charMd, 0, sizeof(charMd));
	memset(&cccdMd, 0, sizeof(cccdMd));
	memset(&attrMd, 0, sizeof(attrMd));
	memset(&attrValue, 0, sizeof(attrValue));

	cccdMd.vloc = BLE_GATTS_VLOC_STACK;
	charMd.p_char_user_desc = (uint8_t *)pChar->pDesc;
	if (pChar->pDesc != nullptr)
	{
		charMd.char_user_desc_max_size = (uint16_t)(strlen(pChar->pDesc) + 1U);
		charMd.char_user_desc_size = charMd.char_user_desc_max_size;
	}

	if (pChar->Property &
		(BT_GATT_CHAR_PROP_NOTIFY | BT_GATT_CHAR_PROP_INDICATE))
	{
		charMd.char_props.notify =
			(pChar->Property & BT_GATT_CHAR_PROP_NOTIFY) != 0;
		charMd.char_props.indicate =
			(pChar->Property & BT_GATT_CHAR_PROP_INDICATE) != 0;
		BLE_GAP_CONN_SEC_MODE_SET_OPEN(&cccdMd.read_perm);
		BtSrvcEncSec(&cccdMd.write_perm, SecType);
		charMd.p_cccd_md = &cccdMd;
	}

	charMd.char_props.broadcast =
		(pChar->Property & BT_GATT_CHAR_PROP_BROADCAST) != 0;
	charMd.char_props.read =
		(pChar->Property & BT_GATT_CHAR_PROP_READ) != 0;
	charMd.char_props.write =
		(pChar->Property & BT_GATT_CHAR_PROP_WRITE) != 0;
	charMd.char_props.write_wo_resp =
		(pChar->Property & BT_GATT_CHAR_PROP_WRITE_WORESP) != 0;
	charMd.char_props.auth_signed_wr =
		(pChar->Property & BT_GATT_CHAR_PROP_AUTH_SIGNED) != 0;

	if (charMd.char_props.read)
	{
		BtSrvcEncSec(&attrMd.read_perm, SecType);
	}
	else
	{
		BLE_GAP_CONN_SEC_MODE_SET_NO_ACCESS(&attrMd.read_perm);
	}

	if (charMd.char_props.write || charMd.char_props.write_wo_resp ||
		charMd.char_props.auth_signed_wr)
	{
		BtSrvcEncSec(&attrMd.write_perm, SecType);
	}
	else
	{
		BLE_GAP_CONN_SEC_MODE_SET_NO_ACCESS(&attrMd.write_perm);
	}

	// A characteristic with a base of its own, such as SMP's, whose
	// characteristic and service UUIDs share no base.
	uint8_t baseidx = pSrvc->Uuid.BaseIdx;
	uuid.type = SoftDeviceUuidType;
	if (pChar->pUuidBase != nullptr)
	{
		int idx = BtUuidAddBase(pChar->pUuidBase);
		if (idx < 0)
		{
			return NRF_ERROR_NO_MEM;
		}
		uint32_t res = sd_ble_uuid_vs_add((ble_uuid128_t const *)pChar->pUuidBase,
			&uuid.type);
		if (res != NRF_SUCCESS)
		{
			return res;
		}
		baseidx = (uint8_t)idx;
	}
	uuid.uuid = pChar->Uuid;
	attrMd.vloc = BLE_GATTS_VLOC_STACK;
	attrMd.vlen = 1;

	attrValue.p_uuid = &uuid;
	attrValue.p_attr_md = &attrMd;
	attrValue.init_offs = 0;
	attrValue.max_len = pChar->MaxDataLen;
	attrValue.init_len = pChar->ValueLen;
	attrValue.p_value = pChar->pValue != nullptr ?
		(uint8_t *)pChar->pValue : &s_EmptyValue;

	ble_gatts_char_handles_t handles;
	memset(&handles, 0, sizeof(handles));
	uint32_t err = sd_ble_gatts_characteristic_add(
		pSrvc->Hdl, &charMd, &attrValue, &handles);
	if (err != NRF_SUCCESS)
	{
		return err;
	}

	pChar->Hdl = handles.value_handle;
	pChar->ValHdl = handles.value_handle;
	pChar->DescHdl = handles.user_desc_handle;
	pChar->CccdHdl = handles.cccd_handle;
	pChar->SccdHdl = handles.sccd_handle;
	pChar->BaseUuidIdx = baseidx;
	pChar->pSrvc = pSrvc;
	return NRF_SUCCESS;
}

bool BtGattSrvcAdd(BtGattSrvc_t *pSrvc)
{
	if (pSrvc == nullptr || pSrvc->pCharArray == nullptr || pSrvc->NbChar <= 0)
	{
		return false;
	}

	// A service is of use only on a link. The first one starts connection
	// support, which is linked through this reference.
	if (BtAppConnInit() == false)
	{
		return false;
	}

	for (BtGattSrvc_t *p = BtGattGetSrvcList(); p != nullptr; p = p->pNext)
	{
		if (p == pSrvc)
		{
			return true;
		}
	}

	// The Generic Access (0x1800) and Generic Attribute (0x1801) services are
	// provided by the SoftDevice itself; sd_ble_gatts_service_add rejects a
	// second registration of them. Treat them as already present so a peripheral
	// that registers the standard services through the generic layer still
	// initializes. Matches the nRF54 port.
	if (pSrvc->UuidSrvc == BT_UUID_GATT_SERVICE_GENERIC_ACCESS ||
		pSrvc->UuidSrvc == BT_UUID_GATT_SERVICE_GENERIC_ATTRIBUTE)
	{
		return true;
	}

	for (int i = 0; i < pSrvc->NbChar; i++)
	{
		BtGattChar_t *pChar = &pSrvc->pCharArray[i];
		if (pChar->ValueLen > pChar->MaxDataLen ||
			(pChar->ValueLen > 0 && pChar->pValue == nullptr))
		{
			return false;
		}
	}

	uint32_t err;
	ble_uuid_t uuid;
	uint8_t softDeviceUuidType = BLE_UUID_TYPE_BLE;
	pSrvc->Uuid.Type = BT_UUID_TYPE_16;
	pSrvc->Uuid.Uuid16 = pSrvc->UuidSrvc;

	if (pSrvc->bCustom)
	{
		int baseIdx = BtUuidAddBase(pSrvc->UuidBase);
		if (baseIdx < 0)
		{
			return false;
		}
		pSrvc->Uuid.BaseIdx = (uint8_t)baseIdx;
		err = sd_ble_uuid_vs_add((ble_uuid128_t *)pSrvc->UuidBase,
			&softDeviceUuidType);
		if (err != NRF_SUCCESS)
		{
			return false;
		}
	}
	else
	{
		pSrvc->Uuid.BaseIdx = 0;
	}

	uuid.type = softDeviceUuidType;
	uuid.uuid = pSrvc->UuidSrvc;
	err = sd_ble_gatts_service_add(
		BLE_GATTS_SRVC_TYPE_PRIMARY, &uuid, &pSrvc->Hdl);
	if (err != NRF_SUCCESS)
	{
		return false;
	}

	for (int i = 0; i < pSrvc->NbChar; i++)
	{
		BtGattChar_t *pChar = &pSrvc->pCharArray[i];
		BTSRVC_SECTYPE sec = (BTSRVC_SECTYPE)(
			pChar->SecType != BT_GAP_SECTYPE_NONE ?
			pChar->SecType : pSrvc->SecType);
		if (BtGattCharAdd(pSrvc, pChar, sec,
			softDeviceUuidType) != NRF_SUCCESS)
		{
			return false;
		}
		pChar->bNotify = false;
		pChar->bIndic = false;
	}

	BtGattInsertSrvcList(pSrvc);
	return true;
}
