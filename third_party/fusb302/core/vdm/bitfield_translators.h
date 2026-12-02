/*******************************************************************************
 * @file third_party/fusb302/core/vdm/bitfield_translators.h
 * @brief Wire-word conversion API for VDM headers and identity VDOs.
 *
 * @details Use the decoder matching the object's role in the validated message.
 * Pass decoded fields to a matching encoder to produce a 32-bit PD word.
 * The declarations use the portable VDM data types from vdm_types.h.
 * Version negotiation and received-length checks remain with the caller.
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
#ifndef __VDM_BITFIELD_TRANSLATORS_H__
#define __VDM_BITFIELD_TRANSLATORS_H__

#include "platform.h"

#ifdef __cplusplus
extern "C"
{
#endif
#
#ifdef FSC_HAVE_VDM
    /*
     * Functions that convert bits into internal header representations...
     */
    /**
     * @brief Decode a raw 32-bit word as a Unstructured VDM header.
     * @param in Raw 32-bit Unstructured VDM header in PD bit numbering.
     * @return Decoded Unstructured VDM header fields.
     */
    UnstructuredVdmHeader getUnstructuredVdmHeader(FSC_U32 in);
    /**
     * @brief Decode a raw 32-bit word as a Structured VDM header.
     * @param in Raw 32-bit Structured VDM header in PD bit numbering.
     * @return Decoded Structured VDM header fields.
     */
    StructuredVdmHeader   getStructuredVdmHeader(FSC_U32 in);
    /**
     * @brief Decode a raw 32-bit word as a ID Header VDO.
     * @param in Raw 32-bit Identity Header VDO in PD bit numbering.
     * @return Decoded Identity Header VDO fields.
     */
    IdHeader              getIdHeader(FSC_U32 in);
    /**
     * @brief Read the structured/unstructured flag from a raw VDM header.
     * @param in Raw 32-bit VDM header word.
     * @return STRUCTURED_VDM if bit 15 is set, otherwise UNSTRUCTURED_VDM.
     */
    VdmType               getVdmTypeOf(FSC_U32 in);
    /*
     * Functions that convert internal header representations into bits...
     */
    /**
     * @brief Encode the Unstructured VDM header fields into a 32-bit wire word.
     * @param in Decoded Unstructured VDM header fields to serialize.
     * @return One 32-bit wire word carrying the Unstructured VDM header.
     */
    FSC_U32 getBitsForUnstructuredVdmHeader(UnstructuredVdmHeader in);
    /**
     * @brief Encode the Structured VDM header fields into a 32-bit wire word.
     * @param in Decoded Structured VDM header fields to serialize.
     * @return One 32-bit wire word carrying the Structured VDM header.
     */
    FSC_U32 getBitsForStructuredVdmHeader(StructuredVdmHeader in);
    /**
     * @brief Encode the ID Header VDO fields into a 32-bit wire word.
     * @param in Decoded Identity Header VDO fields to serialize.
     * @return One 32-bit wire word carrying the Identity Header VDO.
     */
    FSC_U32 getBitsForIdHeader(IdHeader in);

    /*
     * Functions that convert bits into internal VDO representations...
     */
    /**
     * @brief Decode a raw 32-bit word as a Cert Stat VDO.
     * @param in Raw 32-bit Certification Status VDO in PD bit numbering.
     * @return Decoded Certification Status VDO fields.
     */
    CertStatVdo getCertStatVdo(FSC_U32 in);
    /**
     * @brief Decode a raw 32-bit word as a Product VDO.
     * @param in Raw 32-bit Product VDO in PD bit numbering.
     * @return Decoded Product VDO fields.
     */
    ProductVdo  getProductVdo(FSC_U32 in);
    /**
     * @brief Decode a raw 32-bit word as a Cable VDO.
     * @param in Raw 32-bit Cable VDO in PD bit numbering.
     * @return Decoded Cable VDO fields.
     */
    CableVdo    getCableVdo(FSC_U32 in);
    /**
     * @brief Decode a raw 32-bit word as a Alternate Mode Adapter VDO.
     * @param in Raw 32-bit Alternate Mode Adapter VDO in PD bit numbering.
     * @return Decoded Alternate Mode Adapter VDO fields.
     */
    AmaVdo      getAmaVdo(FSC_U32 in);

    /*
     * Functions that convert internal VDO representations into bits...
     */
    /**
     * @brief Encode the Product VDO fields into a 32-bit wire word.
     * @param in Decoded Product VDO fields to serialize.
     * @return One 32-bit wire word carrying the Product VDO.
     */
    FSC_U32 getBitsForProductVdo(ProductVdo in);
    /**
     * @brief Encode the Cert Stat VDO fields into a 32-bit wire word.
     * @param in Decoded Certification Status VDO fields to serialize.
     * @return One 32-bit wire word carrying the Certification Status VDO.
     */
    FSC_U32 getBitsForCertStatVdo(CertStatVdo in);
    /**
     * @brief Encode the Cable VDO fields into a 32-bit wire word.
     * @param in Decoded Cable VDO fields to serialize.
     * @return One 32-bit wire word carrying the Cable VDO.
     */
    FSC_U32 getBitsForCableVdo(CableVdo in);
    /**
     * @brief Encode the Alternate Mode Adapter VDO fields into a 32-bit wire word.
     * @param in Decoded Alternate Mode Adapter VDO fields to serialize.
     * @return One 32-bit wire word carrying the Alternate Mode Adapter VDO.
     */
    FSC_U32 getBitsForAmaVdo(AmaVdo in);

#endif /* __VDM_BITFIELD_TRANSLATORS_H__ */ // header guard

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* FSC_HAVE_VDM */
