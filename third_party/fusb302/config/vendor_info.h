/*******************************************************************************
 * @file third_party/fusb302/config/vendor_info.h
 * @brief Product identity and power capability overrides for this FUSB302 build.
 *
 * @details The core reads these VIF settings to establish its advertised USB PD
 * revision, default discovery identity and Source/Sink PDO values.
 * vendor_info.c and vif_macros.h assemble the configured PDO arrays.
 *
 * Edit the configuration used by the build for the actual product and power
 * path. Fixed PDO voltage and current use 50 mV and 10 mA units. Keep the
 * enabled PDO counts, values and optional features aligned with the hardware.
 * @author   USB PD Firmware Team
 *
 * Copyright 2018 ON Semiconductor. All rights reserved.
 *
 * This software and/or documentation is licensed by ON Semiconductor under
 * limited terms and conditions. The terms and conditions pertaining to the
 * software and/or documentation are available at
 * http://www.onsemi.com/site/pdf/ONSEMI_T&C.pdf
 * ("ON Semiconductor Standard Terms and Conditions of Sale, Section 8 Software").
 *
 * DO NOT USE THIS SOFTWARE AND/OR DOCUMENTATION UNLESS YOU HAVE CAREFULLY
 * READ AND YOU AGREE TO THE LIMITED TERMS AND CONDITIONS. BY USING THIS
 * SOFTWARE AND/OR DOCUMENTATION, YOU AGREE TO THE LIMITED TERMS AND CONDITIONS.
 ******************************************************************************/
#ifndef VENDOR_INFO_H
#define VENDOR_INFO_H

#include "vif_macros.h"

#ifdef __cplusplus
extern "C"
{
#endif
    /* Leave any fields that do not apply as their defaults */
    /*
     * All fields marked as unimplemented are supported by device, but are not
     * part of the example code. Features can be implemented on request.
     */

    /*
     * Change the number of PDOs enabled to the correct value. If you enable PPS
     * PDOs make sure that firmware is built with PPS enabled flag.
     */

#define $VIF_Specification "Revision 1.00, Version 1.0"
#define $VIF_Producer      "USB-IF Vendor Info File Generator, Version 1.1.0.2"
#define $Vendor_Name       "ON Semiconductor"
#define $Model_Part_Number "FUSB302"
#define $Product_Revision  "A_REVA"
#define $TID               "0"
#define VIF_Product_Type   "0"
#define $Port_Label        ""

/* VIF Product */
#define Connector_Type       2 /* 0: Type-A, 1: Type-B, 2: Type-C */
#define USB_PD_Support       YES
#if defined(FSC_HAVE_DRP)
#    define PD_Port_Type         4
#    define Type_C_State_Machine 2
#elif defined(FSC_HAVE_SRC)
#    define PD_Port_Type         3
#    define Type_C_State_Machine 0
#else
#    define PD_Port_Type         0
#    define Type_C_State_Machine 1
#endif
#define Port_Battery_Powered NO
#define BC_1_2_Support       0

/* General PD Settings Tab */
#define PD_Specification_Revision   2 /* PD 3.0 wire encoding */
#define SOP_Capable                 YES /* Always YES */
#define SOP_P_Capable               YES
/* A Thunderbolt adapter can enable reception from a separately addressed cable plug. */
#ifdef USBPD_TBT3_SOP_DOUBLE_PRIME
#    define SOP_PP_Capable          YES
#else
#    define SOP_PP_Capable          NO
#endif
#define SOP_P_Debug_Capable         NO /* Not Currently Implemented */
#define SOP_PP_Debug_Capable        NO /* Not Currently Implemented */
#ifdef USBPD_USB_COMMS_CAPABLE
#    define USB_Comms_Capable YES
#else
#    define USB_Comms_Capable NO
#endif
#define DR_Swap_To_DFP_Supported    NO
#define DR_Swap_To_UFP_Supported    NO
#define Unconstrained_Power         YES
#define VCONN_Swap_To_On_Supported  NO
#define VCONN_Swap_To_Off_Supported NO
#define Responds_To_Discov_SOP_UFP  YES
#define Responds_To_Discov_SOP_DFP  YES
#define Attempts_Discov_SOP         NO

/* USB Type-C Tab */
#define Type_C_Supports_Vconn_Powered_Accessory YES
#define Type_C_Implements_Try_SRC               YES
#define Type_C_Implements_Try_SNK               NO
#define Rp_Value                                0  /* 0: Def 1: 1.5A 2: 3A Advertised*/
#define Type_C_Is_VCONN_Powered_Accessory       NO /* Not Currently Implemented */
#define Type_C_Is_Debug_Target_SRC              YES
#define Type_C_Is_Debug_Target_SNK              YES
#define Type_C_Can_Act_As_Host                  NO /* Not Controlled by this driver */
#define Type_C_Host_Speed                       0  /* Not Controlled by this driver */
#define Type_C_Can_Act_As_Device                NO /* Not Controlled by this driver */
#define Type_C_Device_Speed                     0  /* Not Controlled by this driver */
#define Type_C_Is_Alt_Mode_Controller           NO /* Not Controlled by this driver */
#define Type_C_Is_Alt_Mode_Device               NO /* Not Controlled by this driver */
#define Type_C_Power_Source                     0  /* Not Controlled by this driver */
#define Type_C_BC_1_2_Support                   0  /* Not Controlled by this driver */
#define Type_C_Battery_Powered                  NO /* Not Controlled by this driver */
#define Type_C_Port_On_Hub                      NO /* Not Controlled by this driver */
#define Type_C_Supports_Audio_Accessory         YES
#define Captive_Cable                           NO
#ifdef FSC_HAVE_SRC
#    define Type_C_Sources_VCONN YES
#else
#    define Type_C_Sources_VCONN NO
#endif

/* Source Tab */
#define PD_Power_as_Source         5000 /* mW, 5 V at 1 A */
#define USB_Suspend_May_Be_Cleared YES

#define Sends_Pings NO /* Not Currently Implemented */

/* Fixed PDO voltage is encoded in 50 mV units and current in 10 mA units. */
#define NUMBER_OF_SRC_PDOS_ENABLED 1

#define Src_PDO_Supply_Type1  0   //; 0: Fixed
#define Src_PDO_Peak_Current1 0   //; 0: 100% IOC
#define Src_PDO_Voltage1      100 //; 5V
#define Src_PDO_Max_Current1  100 //; 1A
#define Src_PDO_Min_Voltage1  0   //; 0 V
#define Src_PDO_Max_Voltage1  0   //; 0 V
#define Src_PDO_Max_Power1    0   //; 0 W

#define Src_PDO_Supply_Type2  0 //; 0: Fixed
#define Src_PDO_Peak_Current2 0 //; 0: 100% IOC
#define Src_PDO_Voltage2      0 //; 9V
#define Src_PDO_Max_Current2  0 //; 0.83A
#define Src_PDO_Min_Voltage2  0 //; 0 V
#define Src_PDO_Max_Voltage2  0 //; 0 V
#define Src_PDO_Max_Power2    0 //; 0 W

#define Src_PDO_Supply_Type3  0 //; 3: Augmented
#define Src_PDO_Peak_Current3 0 //; 0: 100% IOC
#define Src_PDO_Voltage3      0
#define Src_PDO_Max_Current3  0 //; 3A
#define Src_PDO_Min_Voltage3  0 //; 3 V
#define Src_PDO_Max_Voltage3  0 //; 11 V
#define Src_PDO_Max_Power3    0 //; 0 W

#define Src_PDO_Supply_Type4  0 //; 0: Fixed
#define Src_PDO_Peak_Current4 0 //; 0: 100% IOC
#define Src_PDO_Voltage4      0
#define Src_PDO_Max_Current4  0
#define Src_PDO_Min_Voltage4  0 //; 0 V
#define Src_PDO_Max_Voltage4  0 //; 0 V
#define Src_PDO_Max_Power4    0 //; 0 W

#define Src_PDO_Supply_Type5  0 //; 0: Fixed
#define Src_PDO_Peak_Current5 0 //; 0: 100% IOC
#define Src_PDO_Voltage5      0
#define Src_PDO_Max_Current5  0
#define Src_PDO_Min_Voltage5  0 //; 0 V
#define Src_PDO_Max_Voltage5  0 //; 0 V
#define Src_PDO_Max_Power5    0 //; 0 W

#define Src_PDO_Supply_Type6  0 //; 0: Fixed
#define Src_PDO_Peak_Current6 0 //; 0: 100% IOC
#define Src_PDO_Voltage6      0
#define Src_PDO_Max_Current6  0
#define Src_PDO_Min_Voltage6  0 //; 0 V
#define Src_PDO_Max_Voltage6  0 //; 0 V
#define Src_PDO_Max_Power6    0 //; 0 W

#define Src_PDO_Supply_Type7  0 //; 0: Fixed
#define Src_PDO_Peak_Current7 0 //; 0: 100% IOC
#define Src_PDO_Voltage7      0
#define Src_PDO_Max_Current7  0
#define Src_PDO_Min_Voltage7  0 //; 0 V
#define Src_PDO_Max_Voltage7  0 //; 0 V
#define Src_PDO_Max_Power7    0 //; 0 W

/* Sink Tab */
#define PD_Power_as_Sink          500 /* mW, 5 V at 100 mA */
#define No_USB_Suspend_May_Be_Set NO
#define GiveBack_May_Be_Set       NO
#define Higher_Capability_Set     NO

/* The initial Sink PDO requests 100 mA at 5 V. Keep it aligned with board consumption. */
#define NUMBER_OF_SNK_PDOS_ENABLED 1

#define Snk_PDO_Supply_Type1 0   //; 0: Fixed
#define Snk_PDO_Voltage1     100 //; 5V
#define Snk_PDO_Op_Current1  10  //; 100mA
#define Snk_PDO_Min_Voltage1 0   //; 0 V
#define Snk_PDO_Max_Voltage1 0   //; 0 V
#define Snk_PDO_Op_Power1    0   //; 0 W

#define Snk_PDO_Supply_Type2 0 //; 0: Fixed
#define Snk_PDO_Voltage2     0 //; 9V
#define Snk_PDO_Op_Current2  0 //; 100mA
#define Snk_PDO_Min_Voltage2 0 //; 0 V
#define Snk_PDO_Max_Voltage2 0 //; 0 V
#define Snk_PDO_Op_Power2    0 //; 0 W

#define Snk_PDO_Supply_Type3 0 //; 0: Fixed
#define Snk_PDO_Voltage3     0
#define Snk_PDO_Op_Current3  0
#define Snk_PDO_Min_Voltage3 0 //; 0 V
#define Snk_PDO_Max_Voltage3 0 //; 0 V
#define Snk_PDO_Op_Power3    0 //; 0 W

#define Snk_PDO_Supply_Type4 0 //; 0: Fixed
#define Snk_PDO_Voltage4     0
#define Snk_PDO_Op_Current4  0
#define Snk_PDO_Min_Voltage4 0 //; 0 V
#define Snk_PDO_Max_Voltage4 0 //; 0 V
#define Snk_PDO_Op_Power4    0 //; 0 W

#define Snk_PDO_Supply_Type5 0 //; 0: Fixed
#define Snk_PDO_Voltage5     0
#define Snk_PDO_Op_Current5  0
#define Snk_PDO_Min_Voltage5 0 //; 0 V
#define Snk_PDO_Max_Voltage5 0 //; 0 V
#define Snk_PDO_Op_Power5    0 //; 0 W

#define Snk_PDO_Supply_Type6 0 //; 0: Fixed
#define Snk_PDO_Voltage6     0
#define Snk_PDO_Op_Current6  0
#define Snk_PDO_Min_Voltage6 0 //; 0 V
#define Snk_PDO_Max_Voltage6 0 //; 0 V
#define Snk_PDO_Op_Power6    0 //; 0 W

#define Snk_PDO_Supply_Type7 0 //; 0: Fixed
#define Snk_PDO_Voltage7     0
#define Snk_PDO_Op_Current7  0
#define Snk_PDO_Min_Voltage7 0 //; 0 V
#define Snk_PDO_Max_Voltage7 0 //; 0 V
#define Snk_PDO_Op_Power7    0 //; 0 W

/* Dual Role Tab */
#define Accepts_PR_Swap_As_Src  NO
#define Accepts_PR_Swap_As_Snk  NO
#define Requests_PR_Swap_As_Src NO
#define Requests_PR_Swap_As_Snk NO

/* SOP Discovery - Part One Tab */
#define Structured_VDM_Version_SOP     2 //; 1: V3.0
#define XID_SOP                        0
#define Data_Capable_as_USB_Host_SOP   NO
#define Data_Capable_as_USB_Device_SOP NO
#define Product_Type_UFP_SOP           0 //; 0: Undefined
#define Product_Type_DFP_SOP           0 //; 0: Undefined
#define Modal_Operation_Supported_SOP  NO
#define USB_VID_SOP                    0x1057
#define PID_SOP                        0x0001
#define bcdDevice_SOP                  0x0000

/* SOP Discovery - Part Two Tab */
#define SVID_fixed_SOP    YES
#define Num_SVIDs_min_SOP 0
#define Num_SVIDs_max_SOP 0

#define SVID1_SOP               0x0000
#define SVID1_modes_fixed_SOP   YES
#define SVID1_num_modes_min_SOP 0
#define SVID1_num_modes_max_SOP 0

#define SVID1_mode1_enter_SOP NO

/* AMA Tab */
#define AMA_HW_Vers            0x0
#define AMA_FW_Vers            0x0
#define AMA_VCONN_reqd         NO
#define AMA_VCONN_power        0 //; 0: 1W
#define AMA_VBUS_reqd          NO
#define AMA_Superspeed_Support 0 //; 0: USB 2.0 only

/* Project related defines */
#define Attempt_DR_Swap_to_Ufp_As_Src    NO
#define Attempt_DR_Swap_to_Dfp_As_Sink   NO
#define Attempt_Vconn_Swap_to_Off_As_Src NO
#define Attempt_Vconn_Swap_to_On_As_Sink NO
#define Attempts_DiscvId_SOP_P_First     YES
/* Display port related configuration */
#define DisplayPort_Auto_Mode_Entry                                                                \
    NO /* Automatically enter display port mode if found, Auto VDM required */
#define DisplayPort_Enabled NO
#define DisplayPort_Preferred_Snk                                                                  \
    NO /* Prefer to be sink when DFP_D & UFP_D capable device attached */
#define DisplayPort_UFP_Capable       YES /* DP Sink */
#define DisplayPort_DFP_Capable       YES /* DP Source */
#define DisplayPort_Signaling         YES /* YES == 0x1, DP Standard signaling */
#define DisplayPort_Receptacle        1   /* DP is presented in Type-C 0 plug, 1 - Receptacle */
#define DisplayPort_USBr2p0Signal_Req NO  /* USB r2.0 isgnaling required */
#define DisplayPort_DFP_Pin_Mask                                                                   \
    DP_PIN_ASSIGN_C | DP_PIN_ASSIGN_D | DP_PIN_ASSIGN_E /* Only Pin Assignment C,D,E supported */
#define DisplayPort_UFP_Pin_Mask        DP_PIN_ASSIGN_NS
#define DisplayPort_UFP_PinAssign_Start 'C'

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* VENDOR_INFO_H */
