/**
 *  stm32tpl --  STM32 C++ Template Peripheral Library
 *  Visit https://github.com/antongus/stm32tpl for new versions
 *
 *  Copyright (c) 2011-2022 Anton B. Gusev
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
 *  file         : stm32_extint.h
 *  description  : External interrupt utility struct
 *
 *  USAGE :
 *    // specialize ExtInt type (pin, edge):
 *    using TheExtInt = ExtInt<Pin<'A', 4>, Edge::Falling>;
 *
 *    // calculate priority
 *    auto priority = NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 1, 0);
 *
 *    // initialize external interrupt (edges, interrupt priority)
 *    TheExtInt::init(priority);
 *
 *    // clear interrupt flag:
 *    TheExtInt::Interrupt::clear();
 *
 *    // enable interrupt
 *    TheExtInt::Interrupt::enable();
 *
 *  NOTE : STM32U0 has separate registers for rising/falling pending flags
 *         (EXTI_RPR1/EXTI_FPR1) and 8-bit fields in EXTI_EXTICRx.
 */

#pragma once

#include "pin.h"
#include <cstdint>

namespace STM32
{

enum class Edge
{
	Falling,
	Rising,
	Both
};

template <typename PinType, Edge edges = Edge::Falling>
struct ExtInt
{
	static constexpr auto port   {PinType::port_no};
	static constexpr auto pin    {PinType::pin};
	static constexpr auto mask   {PinType::mask};
	static constexpr auto idx    {pin >> 2};  // index in EXTICR[] array
#if (defined STM32TPL_STM32U0XX)
	static constexpr auto shift  {(pin & 0x03) * 8};  // U0: 8-bit fields
#else
	static constexpr auto shift  {(pin & 0x03) << 2}; // 4-bit fields
#endif

#if (defined RCC_APB2ENR_SYSCFGEN)
	static void enableClocks() { RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN; __DSB(); }
	static void disableClocks() { RCC->APB2ENR &= ~RCC_APB2ENR_SYSCFGEN; __DSB(); }
#elif (defined RCC_APBENR2_SYSCFGEN)
	static void enableClocks() { RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN; __DSB(); }
	static void disableClocks() { RCC->APBENR2 &= ~RCC_APBENR2_SYSCFGEN; __DSB(); }
#endif

	static void init(uint32_t priority)
	{
#if (defined RCC_APB2ENR_SYSCFGEN) || (defined RCC_APBENR2_SYSCFGEN)
		enableClocks();
#endif

		setEventMask(false);      // disable event on this line
		setInterruptMask(false);  // disable interrupt on this line

		if constexpr (edges == Edge::Falling)
		{
			setRisingEdge(false);
			setFallingEdge(true);
		}
		if constexpr (edges == Edge::Rising)
		{
			setRisingEdge(true);
			setFallingEdge(false);
		}
		if constexpr (edges == Edge::Both)
		{
			setRisingEdge(true);
			setFallingEdge(true);
		}

		setPortSource();

		NVIC_SetPriority(irq, priority);
		NVIC_EnableIRQ(irq);
	}

	struct Interrupt
	{
		static void enable()    { setInterruptMask(true); }
		static void disable()   { setInterruptMask(false); }
		static bool isEnabled() { return isInterruptMasked(); }
		static bool isFired()   { return isPending(); }
		static void clear()     { clearPending(); }
	};

#if (defined STM32TPL_STM32U0XX)
	// STM32U0: линии EXTI 0..15 разделены на три вектора прерываний
	static constexpr IRQn_Type irqn()
	{
		if (PinType::pin < 2)
			return EXTI0_1_IRQn;
		if (PinType::pin < 4)
			return EXTI2_3_IRQn;
		return EXTI4_15_IRQn;
	}
#else
	static constexpr IRQn_Type irqn()
	{
		IRQn_Type ret {EXTI15_10_IRQn};
		switch (PinType::pin)
		{
		case 0 : ret = EXTI0_IRQn; break;
		case 1 : ret = EXTI1_IRQn; break;
		case 2 : ret = EXTI2_IRQn; break;
		case 3 : ret = EXTI3_IRQn; break;
		case 4 : ret = EXTI4_IRQn; break;
		case 5 : ret = EXTI9_5_IRQn; break;
		case 6 : ret = EXTI9_5_IRQn; break;
		case 7 : ret = EXTI9_5_IRQn; break;
		case 8 : ret = EXTI9_5_IRQn; break;
		case 9 : ret = EXTI9_5_IRQn; break;
		default : ret = EXTI15_10_IRQn; break;
		}
		return ret;
	}
#endif
	static constexpr IRQn_Type irq {irqn()};

private:
#if (defined STM32TPL_STM32U0XX)
	// STM32U0: регистры фронтов/флагов раздельные, выбор порта - в самом EXTI (EXTI_EXTICRx)
	static void setRisingEdge(bool on)   { if (on) EXTI->RTSR1 |= mask; else EXTI->RTSR1 &= ~mask; }
	static void setFallingEdge(bool on)  { if (on) EXTI->FTSR1 |= mask; else EXTI->FTSR1 &= ~mask; }
	static void setEventMask(bool on)    { if (on) EXTI->EMR1 |= mask;  else EXTI->EMR1 &= ~mask; }
	static void setInterruptMask(bool on){ if (on) EXTI->IMR1 |= mask;  else EXTI->IMR1 &= ~mask; }
	static bool isInterruptMasked()      { return EXTI->IMR1 & mask; }
	static void setPortSource()
	{
		EXTI->EXTICR[idx] &= ~(0xFFUL << shift);
		EXTI->EXTICR[idx] |= port << shift;
	}
	static bool isPending()  { return (EXTI->RPR1 | EXTI->FPR1) & mask; }
	static void clearPending()
	{
		EXTI->RPR1 = mask;
		EXTI->FPR1 = mask;
	}
#else
	static void setRisingEdge(bool on)   { if (on) EXTI->RTSR |= mask; else EXTI->RTSR &= ~mask; }
	static void setFallingEdge(bool on)  { if (on) EXTI->FTSR |= mask; else EXTI->FTSR &= ~mask; }
	static void setEventMask(bool on)    { if (on) EXTI->EMR |= mask;  else EXTI->EMR &= ~mask; }
	static void setInterruptMask(bool on){ if (on) EXTI->IMR |= mask;  else EXTI->IMR &= ~mask; }
	static bool isInterruptMasked()      { return EXTI->IMR & mask; }
	static void setPortSource()
	{
		SYSCFG->EXTICR[idx] &= ~(0x0FUL << shift);
		SYSCFG->EXTICR[idx] |= port << shift;
	}
	static bool isPending()  { return EXTI->PR & mask; }
	static void clearPending() { EXTI->PR = mask; }
#endif
};

} // namespace STM32
