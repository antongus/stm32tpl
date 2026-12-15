/**
 *  stm32tpl --  STM32 C++ Template Peripheral Library
 *  Visit https://github.com/antongus/stm32tpl for new versions
 *
 *  Copyright (c) 2011-2020 Anton B. Gusev aka AHTOXA
 *
 *  Permission is hereby granted, free of charge, to any person obtaining a copy
 *  of this software and associated documentation files (the "Software"), to deal
 *  in the Software without restriction, including without limitation the rights
 *  to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 *  copies of the Software, and to permit persons to whom the Software is
 *  furnished to do so, subject to the following conditions:
 *
 *  The above copyright notice and this permission notice shall be included in
 *  all copies or substantial portions of the Software.
 *
 *  THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 *  IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 *  FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 *  AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 *  LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 *  OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 *  THE SOFTWARE.
 *
 *
 *  @file         : stm32.h
 *  @description  : Declares special type "chip", which contains MCU-specific info.
 *  created on    : 24.03.2010
 *
 */

#ifndef STM32TPL_STM32_H_INCLUDED
#define STM32TPL_STM32_H_INCLUDED

#include <cstdint>
#include "ioregister.h"
#include "cortex-m3-regs.h"

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wregister"
#endif

#if defined STM32F2XX
#  include "CMSIS/stm32f2xx.h"
#  define STM32TPL_F2xxF4xx
#elif (defined STM32F301x8) || (defined STM32F302x8) || (defined STM32F318xx) || \
    (defined STM32F302xC) || (defined STM32F303xC) || (defined STM32F358xx) || \
    (defined STM32F303x8) || (defined STM32F334x8) || (defined STM32F328xx) || \
    (defined STM32F302xE) || (defined STM32F303xE) || (defined STM32F398xx) || \
    (defined STM32F373xC) || (defined STM32F378xx)
#  include "CMSIS/stm32f3xx.h"
#  define STM32TPL_STM32F3XX
#elif defined STM32F4XX
#  include "CMSIS/stm32f4xx.h"
#  define STM32TPL_F2xxF4xx
#elif (defined STM32F40_41xxx) || (defined STM32F427_437xx) || (defined STM32F429_439xx) || (defined STM32F401xx)
#  define STM32F4XX
#  include "CMSIS/stm32f4xx.h"
#  define STM32TPL_F2xxF4xx
#elif (defined STM32L010x4) || (defined STM32L010x6) || (defined STM32L010x8) || (defined STM32L010xB) || \
    (defined STM32L011xx) || (defined STM32L021xx) || \
    (defined STM32L031xx) || (defined STM32L041xx) || \
    (defined STM32L051xx) || (defined STM32L052xx) || (defined STM32L053xx) || \
    (defined STM32L062xx) || (defined STM32L063xx) || \
    (defined STM32L071xx) || (defined STM32L072xx) || (defined STM32L073xx) || \
    (defined STM32L081xx) || (defined STM32L082xx) || (defined STM32L083xx)
#  define STM32TPL_STM32L0XX
#  include "CMSIS/stm32l0xx.h"
#elif (defined STM32L100xB) || (defined STM32L100xBA) || (defined STM32L100xC) || \
    (defined STM32L151xB) || (defined STM32L151xBA) || (defined STM32L151xC) || (defined STM32L151xCA) || (defined STM32L151xD) || (defined STM32L151xDX) || (defined STM32L151xE) || \
    (defined STM32L152xB) || (defined STM32L152xBA) || (defined STM32L152xC) || (defined STM32L152xCA) || (defined STM32L152xD) || (defined STM32L152xDX) || (defined STM32L152xE) || \
    (defined STM32L162xC) || (defined STM32L162xCA) || (defined STM32L162xD) || (defined STM32L162xDX) || (defined STM32L162xE)
#  define STM32TPL_STM32L1XX
#  include "CMSIS/stm32l1xx.h"
#elif (defined STM32F030x6) || (defined STM32F030x8) || (defined STM32F030xC) || (defined STM32F031x6) || \
    (defined STM32F038xx) || (defined STM32F042x6) || (defined STM32F048x6) || (defined STM32F051x8) || \
    (defined STM32F058xx) || (defined STM32F070x6) || (defined STM32F070xB) || (defined STM32F071xB) || \
    (defined STM32F072xB) || (defined STM32F078xx) || (defined STM32F091xC) || (defined STM32F098xx)
#  define STM32TPL_STM32F0XX
#  include "CMSIS/stm32f0xx.h"
#elif (defined STM32F756xx) || (defined STM32F746xx) || (defined STM32F745xx) || (defined STM32F765xx) || (defined STM32F767xx) \
|| (defined STM32F769xx) || (defined STM32F777xx) || (defined STM32F779xx) || (defined STM32F722xx) || (defined STM32F723xx) \
|| (defined STM32F732xx) || (defined STM32F733xx)
#  define STM32TPL_STM32F7XX
#  include "CMSIS/stm32f7xx.h"
#elif (defined STM32H742xx) || (defined STM32H743xx) || (defined STM32H745xx) || (defined STM32H747xx) \
|| (defined STM32H750xx) || (defined STM32H753xx) || (defined STM32H755xx) || (defined STM32H757xx)
#  define STM32TPL_STM32H7XX
#  include "stm32h7xx.h"
#elif (defined STM32G411xB) || (defined STM32G411xC) || (defined STM32G414xx) || (defined STM32G431xx) || \
    (defined STM32G441xx) || (defined STM32G471xx) || (defined STM32G473xx) || (defined STM32G474xx) || \
    (defined STM32G483xx) || (defined STM32G484xx) || (defined STM32G491xx) || (defined STM32G4A1xx)
#  define STM32TPL_STM32G4XX
#  include "CMSIS/stm32g4xx.h"
#elif (defined STM32F10X_CL) || (defined STM32F10X_HD) || (defined STM32F10X_LD) \
|| (defined STM32F10X_LD_VL) || (defined STM32F10X_MD) || (defined STM32F10X_MD_VL) || (defined STM32F10X_XL)
#  define STM32TPL_STM32F1XX
#  include "CMSIS/stm32f10x.h"
#elif (defined STM32U031xx) || (defined STM32U073xx) || (defined STM32U083xx)
#  define STM32TPL_STM32U0XX
#  include "CMSIS/stm32u0xx.h"
#else
#  error "Unknown chip!"
#endif


#if (defined STM32TPL_STM32L0XX) \
 || (defined STM32TPL_STM32L1XX) \
 || (defined STM32TPL_STM32F3XX) \
 || (defined STM32TPL_STM32F0XX) \
 || (defined STM32TPL_STM32F7XX) \
 || (defined STM32TPL_STM32H7XX) \
 || (defined STM32TPL_STM32G4XX) \
 || (defined STM32TPL_STM32U0XX)
typedef IRQn_Type IRQn;    // in some headers IRQn type was renamed to IRQn_Type.
#endif

/**
 * enum all supported chip types
 */
enum ChipType
{
	stm32F10X_LD,      ///< Low density devices
	stm32F10X_MD,      ///< Medium density devices
	stm32F10X_HD,      ///< High density devices
	stm32F10X_XL,      ///< XL-density devices
	stm32F10X_CL,      ///< Connectivity line devices
	stm32F10X_LD_VL,   ///< Low density Value Line devices
	stm32F10X_MD_VL,   ///< Medium density Value Line devices
	stm32F10X_HD_VL,   ///< High density Value Line devices
	stm32F2XX,         ///< stm32F2xx chips
	stm32F3XX,         ///< stm32F3xx chips
	stm32F4XX,         ///< stm32F4xx chips
	stm32F7XX,         ///< stm32F7xx chips
	stm32H7XX,         ///< stm32H7xx chips
	stm32G4XX,         ///< stm32G4xx chips
	stm32L0XX,         ///< stm32L0xx chips
	stm32F0XX,         ///< stm32F0xx chips
	stm32L1XX,         ///< stm32L1xx chips
	stm32U0XX,         ///< stm32U0xx chips
};


/**
 *  Chip caps structure.
 *  Defines some chip capabilities based on chip type parameter.
 */
template<ChipType chipType> struct ChipCaps;

template<>
struct ChipCaps<stm32F10X_LD>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_MD>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_HD>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_XL>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_CL>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_LD_VL>
{
	static const uint32_t MAX_FREQ = 24000000;
	static const uint32_t APB1_FREQ = 24000000;
	static const uint32_t APB2_FREQ = 24000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_MD_VL>
{
	static const uint32_t MAX_FREQ = 24000000;
	static const uint32_t APB1_FREQ = 24000000;
	static const uint32_t APB2_FREQ = 24000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F10X_HD_VL>
{
	static const uint32_t MAX_FREQ = 24000000;
	static const uint32_t APB1_FREQ = 24000000;
	static const uint32_t APB2_FREQ = 24000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7E8;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7E0;
};

template<>
struct ChipCaps<stm32F2XX>
{
	static const uint32_t MAX_FREQ = 120000000;
	static const uint32_t APB1_FREQ = 30000000;
	static const uint32_t APB2_FREQ = 60000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFF7A10;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFF7A22;
};

template<>
struct ChipCaps<stm32F3XX>
{
	static const uint32_t MAX_FREQ = 72000000;
	static const uint32_t APB1_FREQ = 36000000;
	static const uint32_t APB2_FREQ = 72000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7AC;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7CC;
};

template<>
struct ChipCaps<stm32F4XX>
{
	static const uint32_t MAX_FREQ = 168000000;
	static const uint32_t APB1_FREQ = 42000000;
	static const uint32_t APB2_FREQ = 84000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFF7A10;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFF7A22;
};

template<>
struct ChipCaps<stm32F7XX>
{
	static const uint32_t MAX_FREQ = 216000000;
	static const uint32_t APB1_FREQ = MAX_FREQ/4;
	static const uint32_t APB2_FREQ = MAX_FREQ/2;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFF7A10;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFF7A22;
};

template<>
struct ChipCaps<stm32H7XX>
{
	static const uint32_t MAX_FREQ = 400000000;
	static const uint32_t APB1_FREQ = MAX_FREQ/4;
	static const uint32_t APB2_FREQ = MAX_FREQ/2;
	static const uint32_t DEVICE_ID_ADDR = 0x1FF1E800;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FF1E880;
};

template<>
struct ChipCaps<stm32G4XX>
{
	static const uint32_t MAX_FREQ = 170000000;
	static const uint32_t APB1_FREQ = 170000000;
	static const uint32_t APB2_FREQ = 170000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFF7590UL;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFF75E0;
};

template<>
struct ChipCaps<stm32L0XX>
{
	static const uint32_t MAX_FREQ  = 32000000;
	static const uint32_t APB1_FREQ = 32000000;
	static const uint32_t APB2_FREQ = 32000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FF80050;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FF8007C;
};

template<>
struct ChipCaps<stm32F0XX>
{
	static const uint32_t MAX_FREQ  = 48000000;
	static const uint32_t APB1_FREQ = 48000000;
	static const uint32_t APB2_FREQ = 48000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFFF7AC;
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFFF7CC;
};

template<>
struct ChipCaps<stm32L1XX>
{
	static const uint32_t MAX_FREQ  = 32000000;
	static const uint32_t APB1_FREQ = 32000000;
	static const uint32_t APB2_FREQ = 32000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FF800D0;  // for Cat.3, Cat.4, Cat.5 and Cat.6 devices
	static const uint32_t FLASH_SIZE_ADDR = 0x1FF800CC;  // for Cat.3, Cat.4, Cat.5 and Cat.6 devices
};

template<>
struct ChipCaps<stm32U0XX>
{
	static const uint32_t MAX_FREQ  = 56000000;
	static const uint32_t APB1_FREQ = 56000000;
	static const uint32_t APB2_FREQ = 56000000;
	static const uint32_t DEVICE_ID_ADDR = 0x1FFF6E50;  // UID_BASE
	static const uint32_t FLASH_SIZE_ADDR = 0x1FFF6EA0;  // FLASHSIZE_BASE
};

template<ChipType chipType>
struct ChipInfo : public ChipCaps<chipType>
{
	static const ChipType type = chipType;
	typedef ChipCaps<chipType> caps;

	using caps::MAX_FREQ;
	using caps::APB1_FREQ;
	using caps::APB2_FREQ;
	using caps::DEVICE_ID_ADDR;
	using caps::FLASH_SIZE_ADDR;

	static IRegister<DEVICE_ID_ADDR + 0> serial1;
	static IRegister<DEVICE_ID_ADDR + 4> serial2;
	static IRegister<DEVICE_ID_ADDR + 8> serial3;
	static IRegister<FLASH_SIZE_ADDR, uint16_t> flashSize;

	// Cortex-M3 CPUID register
	static IRegister<0xE000ED00> CPUID;

	// Main Stack Pointer
	static RegisterMSP MSP;
	// Process Stack Pointer
	static RegisterPSP PSP;
	// Process Stack Pointer
	static RegisterCONTROL CONTROL;
};

/**
 * Define "chip" class based on selected chip.
 */

template<ChipType chipType> struct ChipInfo;

#if (defined STM32F10X_LD)
	typedef ChipInfo<stm32F10X_LD> chip;
#elif (defined STM32F10X_MD)
	typedef ChipInfo<stm32F10X_MD> chip;
#elif (defined STM32F10X_HD)
	typedef ChipInfo<stm32F10X_HD> chip;
#elif (defined STM32F10X_XL)
	typedef ChipInfo<stm32F10X_XL> chip;
#elif (defined STM32F10X_CL)
	typedef ChipInfo<stm32F10X_CL> chip;
#elif (defined STM32F10X_LD_VL)
	typedef ChipInfo<stm32F10X_LD_VL> chip;
#elif (defined STM32F10X_MD_VL)
	typedef ChipInfo<stm32F10X_MD_VL> chip;
#elif (defined STM32F2XX)
	typedef ChipInfo<stm32F2XX> chip;
#elif (defined STM32F3)
	typedef ChipInfo<stm32F3XX> chip;
#elif (defined STM32F4XX)
	typedef ChipInfo<stm32F4XX> chip;
#elif (defined STM32TPL_STM32F7XX)
	typedef ChipInfo<stm32F7XX> chip;
#elif (defined STM32TPL_STM32H7XX)
	typedef ChipInfo<stm32H7XX> chip;
#elif (defined STM32TPL_STM32G4XX)
	typedef ChipInfo<stm32G4XX> chip;
#elif (defined STM32TPL_STM32L0XX)
	typedef ChipInfo<stm32L0XX> chip;
#elif (defined STM32TPL_STM32L1XX)
	typedef ChipInfo<stm32L1XX> chip;
#elif (defined STM32TPL_STM32F0XX)
	typedef ChipInfo<stm32F0XX> chip;
#elif (defined STM32TPL_STM32U0XX)
	typedef ChipInfo<stm32U0XX> chip;
#else
#	error Chip type (STM32FXXX_XX) must be defined.
#endif

#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#endif // STM32TPL_STM32_H_INCLUDED
