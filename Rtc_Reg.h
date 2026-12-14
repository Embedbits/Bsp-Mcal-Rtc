/**
 * \author Mr.Nobody
 * \file Rtc_Reg.h
 * \ingroup Rtc
 * \brief Rtc module Reg component header file.
 *
 * This component contains functionality for register operations. It is private to the
 * module (the register access is not shared with other modules). Register and bit field
 * names match Bsp/Ral/CMSIS_ST/Include/stm32c0*xx.h RTC_TypeDef. STM32C0 has no wake-up timer,
 * alarm B, binary mode, option register or TrustZone, their register IDs are not listed.
 *
 */

#ifndef RTC_REG_RTC_REG_H
#define RTC_REG_RTC_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Rtc_Types.h"                      /* Module types definition        */
#include "Gpio_Types.h"                     /* gpio_PortId_t / gpio_PinId_t   */
/* ============================= TYPEDEFS =================================== */

/** \brief List of RTC registers accessed by the module. */
typedef enum
{
    RTC_REG_TR       = 0u, /**< RTC time register                   */
    RTC_REG_DR           , /**< RTC date register                   */
    RTC_REG_SSR          , /**< RTC sub second register             */
    RTC_REG_ICSR         , /**< RTC initialization control / status */
    RTC_REG_PRER         , /**< RTC prescaler register              */
    RTC_REG_CR           , /**< RTC control register                */
    RTC_REG_WPR          , /**< RTC write protection register       */
    RTC_REG_CALR         , /**< RTC calibration register            */
    RTC_REG_SHIFTR       , /**< RTC shift control register          */
    RTC_REG_TSTR         , /**< RTC time-stamp time register        */
    RTC_REG_TSDR         , /**< RTC time-stamp date register        */
    RTC_REG_TSSSR        , /**< RTC time-stamp sub second register  */
    RTC_REG_ALRMAR       , /**< RTC alarm A register                */
    RTC_REG_ALRMASSR     , /**< RTC alarm A sub second register     */
    RTC_REG_SR           , /**< RTC status register                 */
    RTC_REG_SCR          , /**< RTC status clear register           */
    RTC_REG_CNT            /**< Count of available RTC registers    */
}   rtc_RegId_t;


/** \brief One row of the RTC output pin lookup table (the RTC drives the pin, no GPIO configuration). */
typedef struct
{
    rtc_OutputPin_t     PinItem; /**< The enum item this row describes                         */
    rtc_FunctionState_t Out2En;  /**< RTC_FUNCTION_ACTIVE: the pin is RTC_OUT2 (CR.OUT2EN = 1) */
}   rtc_OutputPinInfo_t;


/** \brief One row of the RTC_REFIN pin lookup table (GPIO location of the input). */
typedef struct
{
    rtc_RefInPin_t PinItem;  /**< The enum item this row describes */
    gpio_PortId_t  GpioPort; /**< GPIO port of the pin             */
    gpio_PinId_t   GpioPin;  /**< GPIO pin number                  */
}   rtc_RefInPinInfo_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                        Rtc_Reg_Set_RegBit         ( rtc_RegId_t regId, uint32_t bitMask );
void                        Rtc_Reg_Reset_RegBit       ( rtc_RegId_t regId, uint32_t bitMask );
uint32_t                    Rtc_Reg_Get_RegBit         ( rtc_RegId_t regId, uint32_t bitMask );

void                        Rtc_Reg_Set_RegVal         ( rtc_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Rtc_Reg_Get_RegVal         ( rtc_RegId_t regId, uint32_t regMask );

/* ----------------------------- Write protection ---------------------------- */

void                        Rtc_Reg_Unlock             ( void );
void                        Rtc_Reg_Lock               ( void );

rtc_RequestState_t          Rtc_Reg_EnterInitMode      ( void );
void                        Rtc_Reg_ExitInitMode       ( void );

/* ----------------------------- Pin lookup tables ---------------------------- */

rtc_RequestState_t          Rtc_Reg_Get_OutputPinInfo  ( rtc_OutputPin_t pinItem,
                                                         const rtc_OutputPinInfo_t * * const info );
rtc_RequestState_t          Rtc_Reg_Get_RefInPinInfo   ( rtc_RefInPin_t pinItem,
                                                         const rtc_RefInPinInfo_t * * const info );

#ifdef __cplusplus
}
#endif

#endif /* RTC_REG_RTC_REG_H */
