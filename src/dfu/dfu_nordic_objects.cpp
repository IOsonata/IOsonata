// Nordic Secure DFU command and data objects.
// SPDX-License-Identifier: MIT
#include <string.h>
#include "crc.h"
#include "dfu/dfu_nordic_objects.h"
#include "dfu_nordic_stage.h"

namespace {
enum { VERSION, CREATE, SET_PRN, CRC_GET, EXECUTE, SELECT = 6, MTU, WRITE, PING };
enum { SUCCESS = 1, UNKNOWN = 2, PARAM = 3, SPACE = 4, INVALID = 5, DENIED = 8, FAILED = 10 };

struct Bytes {
	const uint8_t *p;
	uint32_t n;
};

bool Varint(Bytes &Data, uint32_t &Value)
{
	Value = 0;
	for (unsigned shift = 0; Data.n && shift <= 28; shift += 7)
	{
		uint32_t b = *Data.p++;
		Data.n--;
		if (shift == 28 && b > 15)
		{
			return false;
		}
		Value |= (b & 127) << shift;
		if (!(b & 128))
		{
			return true;
		}
	}
	return false;
}

// dfu-cc.proto uses varints and length-delimited fields. Require a single
// occurrence of each requested singular field and consume the entire message.
bool Field(Bytes Data, unsigned Tag, Bytes *pBytes, uint32_t *pNumber)
{
	bool found = false;

	while (Data.n)
	{
		uint32_t key, v;
		if (!Varint(Data, key) || key < 8 || !Varint(Data, v))
		{
			return false;
		}
		unsigned wire = key & 7;
		if ((wire != 0 && wire != 2) || (wire == 2 && v > Data.n))
		{
			return false;
		}
		if ((key >> 3) == Tag)
		{
			if (found || (pBytes ? wire != 2 : wire != 0))
			{
				return false;
			}
			found = true;
			if (pBytes)
			{
				*pBytes = { Data.p, v };
			}
			else
			{
				*pNumber = v;
			}
		}
		if (wire == 2)
		{
			Data.p += v;
			Data.n -= v;
		}
	}
	return found;
}

bool SignedInit(const DfuBootCfg_t &Keys, Bytes Packet, uint32_t &Size, uint8_t Digest[32])
{
	Bytes envelope, cmd, init, signature, hash, digest;
	uint32_t value, type, sd = 0, bl = 0, app = 0;
	DfuImgInfo_t signedInfo = {};

	if (!Field(Packet, 2, &envelope, nullptr) ||
		!Field(envelope, 2, nullptr, &value) || value ||
		!Field(envelope, 3, &signature, nullptr) || signature.n != 64 ||
		!Field(envelope, 1, &cmd, nullptr) || !Field(cmd, 1, nullptr, &value) || value != 1 ||
		!Field(cmd, 2, &init, nullptr) || !Field(init, 4, nullptr, &type) || type > 3 ||
		!Field(init, 8, &hash, nullptr) || !Field(hash, 1, nullptr, &value) || value != 3 ||
		!Field(hash, 2, &digest, nullptr) || digest.n != 32)
	{
		return false;
	}
	if ((!type && !Field(init, 7, nullptr, &app)) ||
		((type & 1) && !Field(init, 5, nullptr, &sd)) ||
		((type & 2) && !Field(init, 6, nullptr, &bl)) || bl > UINT32_MAX - sd)
	{
		return false;
	}
	Size = type ? sd + bl : app;
	for (unsigned i = 0; i < 32; i++)
	{
		signedInfo.Sig[i] = signature.p[31-i];
		signedInfo.Sig[32+i] = signature.p[63-i];
		Digest[i] = digest.p[31-i];
	}
	signedInfo.bSig = true;
	return Size && Keys.pHash->Hash(CRYPTO_HASH_SHA256, init.p, init.n, signedInfo.Sha) == CRYPTO_STATUS_OK &&
		DfuBootVerify(Keys, nullptr, nullptr, signedInfo) == DFU_IMG_OK;
}

bool DataHash(const DfuStore_t &Store, const DfuNordicStage_t &Header, HashEngine &Hash, const uint8_t Expected[32])
{
	alignas(uint64_t) uint8_t ctx[CRYPTO_HASHCTX_MAX];
	uint8_t buf[256];
	uint8_t digest[32];

	if (Hash.HashCtxSize() > sizeof(ctx) || Hash.HashCtxAlign() > alignof(uint64_t) ||
		Hash.HashInit(CRYPTO_HASH_SHA256, ctx) != CRYPTO_STATUS_OK)
	{
		return false;
	}
	for (uint32_t off = 0; off < Header.DataSize; )
	{
		uint32_t n = Header.DataSize - off;
		if (n > sizeof(buf))
		{
			n = sizeof(buf);
		}
		if (!Store.Read(&Store, Header.DataOff + off, buf, n) ||
			Hash.HashUpdate(ctx, buf, n) != CRYPTO_STATUS_OK)
		{
			return false;
		}
		off += n;
	}
	return Hash.HashFinal(ctx, digest) == CRYPTO_STATUS_OK && !memcmp(digest, Expected, sizeof(digest));
}

void Put32(uint8_t *p, uint32_t Value)
{
	for (unsigned i = 0; i < 4; i++)
	{
		p[i] = Value >> (8*i);
	}
}
}

bool DfuNordicObjects::Init(const DfuStore_t &Store, const DfuBootCfg_t &Keys,
							uint8_t *pObject, uint32_t Capacity, uint16_t Mtu)
{
	*this = DfuNordicObjects();
	if (!Store.Read || !Store.Write || !Store.Erase || !Store.WriteGran ||
		!pObject || Capacity < DFU_NORDIC_INIT_MAX || Capacity % Store.WriteGran || Mtu < 16 ||
		!Keys.pHash || !Keys.pSign || !Keys.pKey || Keys.NbKey <= 0)
	{
		return false;
	}
	vpStore = &Store;
	vpKeys = &Keys;
	vpObject = pObject;
	vCapacity = Capacity;
	vMtu = Mtu;
	return true;
}

int DfuNordicObjects::Execute(void)
{
	DfuMap_t map = { (uintptr_t)vpObject, vUsed };
	DfuSource_t source = { DfuMapRead, &map, vUsed };
	uint32_t size;

	if (!vOpen)
	{
		return ((vType == 1 && vInitSize) || (vType == 2 && vOffset)) ? SUCCESS : DENIED;
	}
	if (vOpen != vType || vUsed != vExpected)
	{
		return DENIED;
	}
	if (vType == 1)
	{
		if (!SignedInit(*vpKeys, { vpObject, vUsed }, size, vDigest))
		{
			return INVALID;
		}
		if (DfuNordicBegin(*vpStore, vUsed, size, vHeader) != DFU_IMG_OK ||
			!DfuNordicWrite(*vpStore, DFU_NORDIC_FILES_OFF, source))
		{
			return FAILED;
		}
		vInitSize = vUsed;
		vInitCrc = vObjectCrc;
	}
	else
	{
		if (!DfuNordicWrite(*vpStore, vHeader.DataOff + vOffset, source))
		{
			// A write can fail part way through a program unit. A new
			// signed command erases the partition before retransmission.
			vOpen = 0;
			vInitSize = 0;
			vOffset = 0;
			vCrc = 0;
			return FAILED;
		}
		if (vUsed == vHeader.DataSize - vOffset)
		{
			if (!DataHash(*vpStore, vHeader, *vpKeys->pHash, vDigest))
			{
				vOpen = 0;
				vInitSize = 0;
				vOffset = 0;
				vCrc = 0;
				return INVALID;
			}
			if (!vpStore->Write(vpStore, 0, &vHeader, sizeof(vHeader)))
			{
				vOpen = 0;
				vInitSize = 0;
				vOffset = 0;
				vCrc = 0;
				return FAILED;
			}
			vbPending = true;
		}
		vOffset += vUsed;
		vCrc = vObjectCrc;
	}
	vOpen = 0;
	vUsed = 0;
	return SUCCESS;
}

uint32_t DfuNordicObjects::Request(const uint8_t *p, uint32_t Size, uint8_t Reply[15])
{
	uint32_t count = 3;
	uint32_t offset, crc, len;
	uint8_t op;

	if (!vpStore || !p || !Size || !Reply)
	{
		return 0;
	}
	op = *p++;
	Size--;
	Reply[0] = 0x60;
	Reply[1] = op;
	Reply[2] = SUCCESS;
	switch (op)
	{
		case VERSION:
			if (Size) break;
			Reply[3] = 1;
			return 4;
		case PING:
			if (Size != 1) break;
			Reply[3] = p[0];
			return 4;
		case MTU:
			if (Size) break;
			Reply[3] = vMtu;
			Reply[4] = vMtu >> 8;
			return 5;
		case SET_PRN:
			if (Size != 2) break;
			vPrn = p[0] | (p[1] << 8);
			vPackets = 0;
			return 3;
		case CREATE:
			if (Size != 5 || (p[0] != 1 && p[0] != 2)) break;
			len = (uint32_t)p[1] | ((uint32_t)p[2] << 8) |
				  ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 24);
			if (vbPending || (p[0] == 2 && !vInitSize))
			{
				Reply[2] = DENIED;
				return 3;
			}
			if (!len || len > (p[0] == 1 ? DFU_NORDIC_INIT_MAX : vCapacity) ||
				(p[0] == 2 && (len > vHeader.DataSize - vOffset ||
				(len < vHeader.DataSize - vOffset && len % vpStore->WriteGran))))
			{
				Reply[2] = SPACE;
				return 3;
			}
			vType = p[0];
			vOpen = vType;
			vExpected = len;
			vUsed = 0;
			vPackets = 0;
			if (vType == 1)
			{
				vInitSize = 0;
				vInitCrc = 0;
				vOffset = 0;
				vCrc = 0;
			}
			vObjectCrc = vCrc;
			return 3;
		case EXECUTE:
			if (Size) break;
			Reply[2] = Execute();
			return 3;
		case WRITE:
			if (!Size || Size > vMtu || !vOpen || vOpen != vType || Size > vExpected - vUsed)
			{
				Reply[2] = DENIED;
				return 3;
			}
			memcpy(vpObject + vUsed, p, Size);
			vUsed += Size;
			vObjectCrc = crc32_ieee_cont(vObjectCrc, p, Size);
			if (!vPrn || ++vPackets < vPrn)
			{
				return 0;
			}
			vPackets = 0;
			Reply[1] = CRC_GET;
			break;
		case CRC_GET:
			if (Size || !vType) break;
			break;
		case SELECT:
			if (Size != 1 || (p[0] != 1 && p[0] != 2)) break;
			vType = p[0];
			Put32(Reply + count, vType == 1 ? DFU_NORDIC_INIT_MAX : vCapacity);
			count += 4;
			break;
		default:
			Reply[2] = UNKNOWN;
			return count;
	}
	if (Reply[1] != CRC_GET && (op != SELECT || count != 7))
	{
		Reply[2] = PARAM;
		return 3;
	}
	if (op == CRC_GET && (Size || !vType))
	{
		Reply[2] = PARAM;
		return 3;
	}
	offset = vType == 1 ? vInitSize : vOffset;
	crc = vType == 1 ? vInitCrc : vCrc;
	if (vOpen && vOpen == vType)
	{
		offset += vUsed;
		crc = vObjectCrc;
	}
	Put32(Reply + count, offset);
	Put32(Reply + count + 4, crc);
	return count + 8;
}

bool DfuNordicSerial::Init(DfuNordicObjects &Objects, DeviceIntrf &Port, uint8_t *pFrame, uint16_t Size)
{
	if (!pFrame || !Objects.Mtu() || Size <= Objects.Mtu() || !vSlip.Init(&Port, false))
	{
		return false;
	}
	vpObjects = &Objects;
	vpFrame = pFrame;
	vSize = Size;
	vUsed = 0;
	vbDrop = false;
	vpFrame[0] = 0;
	return true;
}

bool DfuNordicSerial::Poll(void)
{
	uint8_t reply[15];
	bool served = false;

	while (vpFrame)
	{
		uint8_t *p = vpFrame + vUsed;
		int room = vSize - vUsed;
		int n = vSlip.Rx(0, p, room);
		if (n < 0)
		{
			return served;
		}
		if (!vbDrop)
		{
			vUsed += n;
		}
		if (vSlip.RxCompleted())
		{
			if (!vbDrop && vUsed)
			{
				uint32_t len = vpObjects->Request(vpFrame, vUsed, reply);
				if (len)
				{
					vSlip.Tx(0, reply, len);
				}
				served = true;
			}
			vUsed = 0;
			vbDrop = false;
			vpFrame[0] = 0;
		}
		else if (vUsed == vSize)
		{
			vUsed = 0;
			vbDrop = true;
			vpFrame[0] = 0;
		}
		else if (vbDrop)
		{
			vpFrame[0] = n < room ? p[n] : 0;
		}
		if (!n && !vSlip.RxCompleted())
		{
			break;
		}
	}
	return served;
}
