/**-------------------------------------------------------------------------
@file	mag_mmc5983ma.h

@brief	MEMSIC MMC5983MA 3 axis magnetometer

+-8 gauss, 18 bits, 16384 LSB per gauss, I2C up to 400 kHz or SPI up to 10 MHz,
mode 3, 4 wire or 3 wire.

@author	Hoang Nguyen Hoan
@date	Jan. 2, 2027

@license

MIT License

Copyright (c) 2027, I-SYST inc., all rights reserved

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
#ifndef __MAG_MMC5983MA_H__
#define __MAG_MMC5983MA_H__

#include <stdint.h>

#include "sensors/mag_sensor.h"

/** @addtogroup Sensors
  * @{
  */

#define MMC5983MA_I2C_DEV_ADDR			0x30	//!< Fixed address

#define MMC5983MA_ADC_RANGE				131072	//!< LSB at 8 gauss, also the output at zero field
#define MMC5983MA_SENSITIVITY			16384	//!< LSB per gauss

// X, Y then Z, bits 17:10 then 9:2, then the bits 1:0 of the 3 axes
#define MMC5983MA_XOUT0_REG						0x00
#define MMC5983MA_XYZOUT2_REG					0x06
#define MMC5983MA_TOUT_REG						0x07	//!< -75 to 125 C

#define MMC5983MA_STATUS_REG					0x08
#define MMC5983MA_STATUS_MEAS_M_DONE									(1<<0)	//!< Field measured, write 1 to clear the interrupt
#define MMC5983MA_STATUS_MEAS_T_DONE									(1<<1)	//!< Temperature measured, write 1 to clear the interrupt
#define MMC5983MA_STATUS_OTP_READ_DONE									(1<<4)

// The control registers are write only
#define MMC5983MA_CTRL0_REG						0x09
#define MMC5983MA_CTRL0_TM_M											(1<<0)	//!< Measure the field
#define MMC5983MA_CTRL0_TM_T											(1<<1)	//!< Measure the temperature, not with TM_M
#define MMC5983MA_CTRL0_INT_MEAS_DONE_EN								(1<<2)	//!< Interrupt at the end of a measurement
#define MMC5983MA_CTRL0_SET												(1<<3)	//!< SET pulse, 500 ns
#define MMC5983MA_CTRL0_RESET											(1<<4)	//!< RESET pulse, 500 ns
#define MMC5983MA_CTRL0_AUTO_SR_EN										(1<<5)	//!< Automatic SET/RESET
#define MMC5983MA_CTRL0_OTP_READ										(1<<6)

#define MMC5983MA_CTRL1_REG						0x0A
#define MMC5983MA_CTRL1_BW_MASK											(3<<0)	//!< Measurement time
#define MMC5983MA_CTRL1_BW_8MS											(0<<0)	//!< 0.4 mG RMS noise
#define MMC5983MA_CTRL1_BW_4MS											(1<<0)	//!< 0.6 mG
#define MMC5983MA_CTRL1_BW_2MS											(2<<0)	//!< 0.8 mG
#define MMC5983MA_CTRL1_BW_0_5MS										(3<<0)	//!< 1.2 mG
#define MMC5983MA_CTRL1_X_INHIBIT										(1<<2)
#define MMC5983MA_CTRL1_YZ_INHIBIT										(3<<3)
#define MMC5983MA_CTRL1_SW_RST											(1<<7)	//!< Same as a power up, 10 ms

#define MMC5983MA_CTRL2_REG						0x0B
#define MMC5983MA_CTRL2_CM_FREQ_MASK									(7<<0)	//!< Continuous mode rate
#define MMC5983MA_CTRL2_CM_FREQ_OFF										(0<<0)
#define MMC5983MA_CTRL2_CM_FREQ_1HZ										(1<<0)
#define MMC5983MA_CTRL2_CM_FREQ_10HZ									(2<<0)
#define MMC5983MA_CTRL2_CM_FREQ_20HZ									(3<<0)
#define MMC5983MA_CTRL2_CM_FREQ_50HZ									(4<<0)
#define MMC5983MA_CTRL2_CM_FREQ_100HZ									(5<<0)
#define MMC5983MA_CTRL2_CM_FREQ_200HZ									(6<<0)	//!< With BW_4MS
#define MMC5983MA_CTRL2_CM_FREQ_1000HZ									(7<<0)	//!< With BW_0_5MS
#define MMC5983MA_CTRL2_CMM_EN											(1<<3)	//!< Continuous mode
#define MMC5983MA_CTRL2_PRD_SET_MASK									(7<<4)	//!< Measurements between two periodic SET
#define MMC5983MA_CTRL2_EN_PRD_SET										(1<<7)	//!< Periodic SET, with AUTO_SR_EN and CMM_EN

#define MMC5983MA_CTRL3_REG						0x0C
#define MMC5983MA_CTRL3_ST_ENP											(1<<1)	//!< Saturation check, current in the coil
#define MMC5983MA_CTRL3_ST_ENM											(1<<2)	//!< Same, other direction
#define MMC5983MA_CTRL3_SPI_3W											(1<<6)	//!< SPI 3 wire

#define MMC5983MA_PRODUCT_ID_REG				0x2F
#define MMC5983MA_PRODUCT_ID											0x30

#ifdef __cplusplus

class MagMmc5983ma : public MagSensor {
public:
	MagMmc5983ma();

	/**
	 * @brief	Initialize the magnetometer.
	 *
	 * Cfg.DevAddr is the chip select index on SPI, not used on I2C.
	 * Cfg.OpMode SENSOR_OPMODE_SINGLE measures once on each StartSampling, else
	 * the device measures continuously at the rate of Cfg.Freq. The INT pin is
	 * active high, Cfg.IntPol is not used. The device has no FIFO, Cfg.bFifoEn
	 * is not used. A SPI interface with SPIPHY_3WIRE sets the device for 3 wire.
	 *
	 * It measures the offset, see MeasureOffset: about 60 ms in all.
	 */
	virtual bool Init(const MagSensorCfg_t &Cfg, DeviceIntrf * const pIntrf, Timer * const pTimer = NULL);

	/**
	 * @brief	Set the output data rate.
	 *
	 * @param	Freq : Frequency in mHz. In continuous mode 1, 10, 20, 50, 100,
	 * 				   200 or 1000 Hz. In single mode StartSampling gives the
	 * 				   rate.
	 *
	 * @return	Actual frequency in mHz, the closest one
	 */
	virtual uint32_t SamplingFrequency(uint32_t Freq);
	virtual uint32_t SamplingFrequency() { return MagSensor::SamplingFrequency(); }

	/**
	 * @brief	Set the measurement time in single mode.
	 *
	 * MAGSENSOR_PRECISION_HIGH measures in 8 ms with 0.4 mG RMS noise, else in
	 * 0.5 ms with 1.2 mG. In continuous mode the rate gives the time: 8 ms up
	 * to 100 Hz, 4 ms at 200 Hz, 0.5 ms at 1000 Hz. The output is 18 bits in
	 * all cases.
	 */
	virtual MAGSENSOR_PRECISION Precision(MAGSENSOR_PRECISION Val);
	virtual MAGSENSOR_PRECISION Precision() { return vPrecision; }

	/**
	 * @brief	Calibration with the exact scale of the device.
	 *
	 * The scale of the device, 6.1 nT per LSB, is not an integer: these use it
	 * in floating point, the Sensitivity of the data is rounded.
	 * Offset is in LSB, as in MagSensor.
	 */
	virtual void SetCalibration(const float (&Gain)[3][3], const float (&Offset)[3]);
	virtual void ClearCalibration();

	/**
	 * @brief	Measure the offset of the sensor and its temperature.
	 *
	 * Measures the field after a SET pulse then after a RESET pulse, which
	 * inverts the response to the field but not the offset. UpdateData removes
	 * the offset. It changes with the temperature: call it again when the
	 * temperature has changed, or after a field above 10 gauss. Blocking, about
	 * 40 ms. Do not call it from an interrupt.
	 *
	 * The temperature in the data is the one measured here.
	 *
	 * @return	true - Success
	 */
	bool MeasureOffset();

	virtual bool Enable();
	virtual void Disable();
	virtual void Reset();
	virtual bool StartSampling();
	virtual bool UpdateData();
	virtual void IntHandler();
	virtual bool Read(MagSensorRawData_t &Data) { return MagSensor::Read(Data); }
	virtual bool Read(MagSensorData_t &Data) { return MagSensor::Read(Data); }

private:
	bool Init(uint32_t DevAddr, DeviceIntrf * const pIntrf, Timer * const pTimer);
	bool WriteReg(uint8_t Reg, uint8_t Val);
	bool Measure(uint8_t Start, uint8_t Done);
	bool ReadField(int32_t (&Val)[3]);
	bool Run();

	int32_t vOffset[3];		//!< Offset of the sensor in LSB
	uint8_t vCtrl3;			//!< CTRL3 value, lost by a reset
	uint8_t vIntEn;			//!< CTRL0 interrupt enable bit
	uint8_t vCmFreq;		//!< CTRL2 rate code of the continuous mode
	uint8_t vBw;			//!< CTRL1 measurement time
};

extern "C" {
#endif // __cplusplus


#ifdef __cplusplus
}
#endif // __cplusplus

/** @} End of group Sensors */

#endif // __MAG_MMC5983MA_H__
