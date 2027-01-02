/* zADS1115.cpp - ADS1115 (WAS) on I2C.
   Part of AiO_WEB, Teensy 4.1 firmware for the AiO v4.5 boards.
   ADS1115-Lite by Terry Myers (github.com/terryjmyers/ADS1115-Lite), adapted from the Adafruit
   ADS1015/ADS1115 library, as used in the AgOpenGPS AiO firmware. Original header kept below.
   Changes 2026 by Claude (Anthropic) for renatorgr: a note about Wire1; Wire1 no longer started in the constructor
   (with Teensyduino 1.58 and newer it ran before Wire1 existed: crash before setup); autosteerSetup() does it.
   Licence: same as the originals (see their headers); this firmware as a whole: GNU GPL v3 or later (COPYING).
*/
/**************************************************************************/
/*!
  Adapted from adafruit ADS1015/ADS1115 library

    v1.0 - First release
*/
/**************************************************************************/

#include "Arduino.h"
#include "zADS1115.h"

/**************************************************************************/
/*!
    @brief  Instantiates a new ADS1115 class w/appropriate properties
*/
/**************************************************************************/
ADS1115_lite::ADS1115_lite(uint8_t i2cAddress) {
	// NOTE: uses Wire1 (Teensy pins 16 = SCL1 and 17 = SDA1: SCL_LV / SDA_LV on the AiO v4.5 Micro and
	// Standard, through the level shifters), not Wire (pins 18/19, the BNO085).
	// Confirmed working on this board's wiring - do not change without
	// verifying which I2C bus the ADS1115 is actually connected to.
	// Wire1 is NOT touched here: this constructor runs for the global "adc" before setup(), and from
	// Teensyduino 1.58 the Wire objects are built at that time too, after the sketch's globals, so
	// Wire1.begin() here used an empty Wire1 and the Teensy crashed before setup(). autosteerSetup()
	// starts Wire1 (Wire1.end(); Wire1.begin();) before the first use of the ADS1115.
	_i2cAddress = i2cAddress;
	_gain = ADS1115_REG_CONFIG_PGA_2_048V; /* +/- 6.144V range (limited to VDD +0.3V max!) */
	_mux = ADS1115_REG_CONFIG_MUX_DIFF_0_1; /* to default */
	_rate = ADS1115_REG_CONFIG_DR_128SPS; /* to default */
}

/**************************************************************************/
/*!
    @brief  Sets up the HW (reads coefficients values, etc.)
*/
/**************************************************************************/
bool ADS1115_lite::testConnection() {
  Wire1.beginTransmission(_i2cAddress);
  Wire1.write(ADS1115_REG_POINTER_CONVERT);
  Wire1.endTransmission();
  Wire1.requestFrom(_i2cAddress, (uint8_t)2);
  if (Wire1.available()) {
    return 1;
  }
  return 0;
}

/**************************************************************************/
/*!
    @brief  Sets the gain and input voltage range.  Valid numbers:
	 ADS1115_REG_CONFIG_PGA_6_144V   (0x0000)  // +/-6.144V range = Gain 2/3
	 ADS1115_REG_CONFIG_PGA_4_096V   (0x0200)  // +/-4.096V range = Gain 1
	 ADS1115_REG_CONFIG_PGA_2_048V   (0x0400)  // +/-2.048V range = Gain 2 (default)
	 ADS1115_REG_CONFIG_PGA_1_024V   (0x0600)  // +/-1.024V range = Gain 4
	 ADS1115_REG_CONFIG_PGA_0_512V   (0x0800)  // +/-0.512V range = Gain 8
	 ADS1115_REG_CONFIG_PGA_0_256V   (0x0A00)  // +/-0.256V range = Gain 16
*/
/**************************************************************************/
void ADS1115_lite::setGain(uint16_t gain) {
  _gain = gain;
}

/**************************************************************************/
/*!
    @brief  Sets the mux.  Valid numbers:
	ADS1115_REG_CONFIG_MUX_DIFF_0_1 (0x0000)  // Differential P = AIN0, N = AIN1 (default)
	ADS1115_REG_CONFIG_MUX_DIFF_0_3 (0x1000)  // Differential P = AIN0, N = AIN3
	ADS1115_REG_CONFIG_MUX_DIFF_1_3 (0x2000)  // Differential P = AIN1, N = AIN3
	ADS1115_REG_CONFIG_MUX_DIFF_2_3 (0x3000)  // Differential P = AIN2, N = AIN3
	ADS1115_REG_CONFIG_MUX_SINGLE_0 (0x4000)  // Single-ended AIN0
    ADS1115_REG_CONFIG_MUX_SINGLE_1 (0x5000)  // Single-ended AIN1
    ADS1115_REG_CONFIG_MUX_SINGLE_2 (0x6000)  // Single-ended AIN2
    ADS1115_REG_CONFIG_MUX_SINGLE_3 (0x7000)  // Single-ended AIN3
*/
/**************************************************************************/
void ADS1115_lite::setMux(uint16_t mux) {
  _mux = mux;
}
/**************************************************************************/
/*!
    @brief  Sets the mux.  Valid numbers:
	ADS1115_REG_CONFIG_MUX_DIFF_0_1 (0x0000)  // Differential P = AIN0, N = AIN1 (default)
	ADS1115_REG_CONFIG_MUX_DIFF_0_3 (0x1000)  // Differential P = AIN0, N = AIN3
	ADS1115_REG_CONFIG_MUX_DIFF_1_3 (0x2000)  // Differential P = AIN1, N = AIN3
	ADS1115_REG_CONFIG_MUX_DIFF_2_3 (0x3000)  // Differential P = AIN2, N = AIN3
	ADS1115_REG_CONFIG_MUX_SINGLE_0 (0x4000)  // Single-ended AIN0
    ADS1115_REG_CONFIG_MUX_SINGLE_1 (0x5000)  // Single-ended AIN1
    ADS1115_REG_CONFIG_MUX_SINGLE_2 (0x6000)  // Single-ended AIN2
    ADS1115_REG_CONFIG_MUX_SINGLE_3 (0x7000)  // Single-ended AIN3
*/
/**************************************************************************/
void ADS1115_lite::setSampleRate(uint8_t rate) {
  _rate = rate;
}
/**************************************************************************/
/*!
		Trigger Conversion to Read later
*/
/**************************************************************************/
void ADS1115_lite::triggerConversion() {

  //Bits 0 through 4 deal with the comparator function.  The combined default value for these bits is 0x0003
  uint16_t config = 0x0003; // Disable the comparator (default val)

  // OR in the Data rate or Sample Per Seconds bits 5 through 7
  config |= _rate;

  // OR in the mode bit 8
  config |= ADS1115_REG_CONFIG_MODE_SINGLE; // Single-shot mode (default)

  // OR in the PGA/voltage range bits 9 through 11
  config |= _gain;

  // OR in the mux channel, bits 12 through 14
  config |= _mux;

  // OR in the start conversion bit bit 15
  config |= ADS1115_REG_CONFIG_OS_SINGLE;

  // Write config register to the ADC
  Wire1.beginTransmission(_i2cAddress);
  Wire1.write(ADS1115_REG_POINTER_CONFIG);
  Wire1.write((uint8_t)(config >> 8));
  Wire1.write((uint8_t)(config & 0xFF));
  _asked = Wire1.endTransmission() == 0;   // AiO_WEB: not taken, the register still has the conversion before: no reading
}

/**************************************************************************/
/*!
    @brief  Waits and returns the  last conversion results
*/
/**************************************************************************/
int16_t ADS1115_lite::getConversion() {  // Wait for the conversion to complete
  //do {
  //  } while(!isConversionDone());  Brian Tee - no waiting

  // Read the conversion results
  Wire1.beginTransmission(_i2cAddress); //Sets the Address of the ADS1115.
  Wire1.write(ADS1115_REG_POINTER_CONVERT); //queue the data to be sent, in this case modify the pointer register so that the following RequestFrom reads the conversion register
  // AiO_WEB: no answer (the chip lost its power, its bus is held) is no reading. Read all the same it was 0 V (-1), and with
  // the WAS on the differential input 0 V is a wheel angle like any other.
  answered = _asked && Wire1.endTransmission() == 0 && Wire1.requestFrom(_i2cAddress, (uint8_t)2) == 2; //Send the data, then request the 2 byte conversion register
  if (!answered) return _last;
  const uint8_t hi = Wire1.read(); //Read each byte.  Shift the first byte read 8 bits to the left and OR it with the second byte.
  return _last = (int16_t)((hi << 8) | (uint8_t)Wire1.read());

}
/**************************************************************************/
/*!
    @brief  returns true if the conversion is done
*/
/**************************************************************************/
bool ADS1115_lite::isConversionDone() {

  Wire1.beginTransmission(_i2cAddress); //Sets the Address of the ADS1115.
  Wire1.write(ADS1115_REG_POINTER_CONFIG); //queue the data to be sent, in this case modify the pointer register so that the following RequestFrom reads the config register
  Wire1.endTransmission(); //Set the stop bit

  Wire1.requestFrom(_i2cAddress, (uint8_t)2); //Request 2 byte config register
  return ((Wire1.read() << 8) | Wire1.read()) >> 15 ; //Read 2 bytes.  Return the most signifagant bit
}
