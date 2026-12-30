#pragma once
/* USB 2.0 High-Speed UVC 1.1 protocol engine, descriptor builder,
 * Bulk IN 12-byte payload framer, full-res RGGB10 -> YUY2 integer debayer with
 * inline Gray-World AWB & brightness, and damped Mean-Luma AE/AWB controller.
 *
 * Pure freestanding C++20 header with ZERO kernelcache dependencies so identical
 * code compiles in both the ARM64 macOS 27.2.1 kext (-mgeneral-regs-only) and
 * the host ASan/UBSan verification test suite.
 */

#include <stddef.h>
#include <stdint.h>

#include "cam_rp1_regs.hpp"

namespace pectin::cam::uvc {

/* =========================================================================
 * 1. USB 2.0 & UVC 1.1 Constants & Standard Setup Packet
 * ========================================================================= */
inline constexpr uint16_t kUsbVendorIdPi5       = 0x2E8Au; /* Raspberry Pi Ltd */
inline constexpr uint16_t kUsbProductIdCamBase  = 0xC001u; /* CAM0=0xC001, CAM1=0xC002 */
inline constexpr uint8_t  kUvcBulkInEpAddr      = 0x81u;
inline constexpr uint16_t kUvcBulkMaxPacket     = 512u;    /* USB 2.0 High-Speed Bulk */
inline constexpr uint32_t kUvcClockFreqHz       = 24000000u; /* 24 MHz PTS/SCR clock */
inline constexpr uint32_t kUvcDefaultInterval   = 333333u; /* 30.000 fps in 100 ns units */
inline constexpr uint32_t kUvcMaxPayloadBytes   = 65536u;

/* USB Standard Requests */
inline constexpr uint8_t kUsbReqGetStatus        = 0x00u;
inline constexpr uint8_t kUsbReqClearFeature     = 0x01u;
inline constexpr uint8_t kUsbReqSetFeature       = 0x03u;
inline constexpr uint8_t kUsbReqSetAddress       = 0x05u;
inline constexpr uint8_t kUsbReqGetDescriptor    = 0x06u;
inline constexpr uint8_t kUsbReqGetConfiguration = 0x08u;
inline constexpr uint8_t kUsbReqSetConfiguration = 0x09u;
inline constexpr uint8_t kUsbReqGetInterface     = 0x0Au;
inline constexpr uint8_t kUsbReqSetInterface     = 0x0Bu;

/* USB Descriptor Types */
inline constexpr uint8_t kUsbDescDevice          = 0x01u;
inline constexpr uint8_t kUsbDescConfiguration   = 0x02u;
inline constexpr uint8_t kUsbDescString          = 0x03u;
inline constexpr uint8_t kUsbDescInterface       = 0x04u;
inline constexpr uint8_t kUsbDescEndpoint        = 0x05u;
inline constexpr uint8_t kUsbDescDeviceQualifier = 0x06u;
inline constexpr uint8_t kUsbDescIad             = 0x0Bu;
inline constexpr uint8_t kUsbDescCsInterface     = 0x24u;

/* UVC 1.1 Class Requests */
inline constexpr uint8_t kUvcSetCur  = 0x01u;
inline constexpr uint8_t kUvcGetCur  = 0x81u;
inline constexpr uint8_t kUvcGetMin  = 0x82u;
inline constexpr uint8_t kUvcGetMax  = 0x83u;
inline constexpr uint8_t kUvcGetRes  = 0x84u;
inline constexpr uint8_t kUvcGetLen  = 0x85u;
inline constexpr uint8_t kUvcGetInfo = 0x86u;
inline constexpr uint8_t kUvcGetDef  = 0x87u;

/* UVC Entity IDs & Control Selectors */
inline constexpr uint8_t kUvcEntityCameraTerm = 1u;
inline constexpr uint8_t kUvcEntityProcUnit   = 2u;
inline constexpr uint8_t kUvcEntityOutTerm    = 3u;

inline constexpr uint8_t kUvcVcReqErrorCodeCtrl = 0x02u;
inline constexpr uint8_t kUvcCtAeModeCtrl       = 0x02u;
inline constexpr uint8_t kUvcCtExposureAbsCtrl  = 0x04u;
inline constexpr uint8_t kUvcPuBrightnessCtrl   = 0x02u;
inline constexpr uint8_t kUvcPuGainCtrl         = 0x04u;
inline constexpr uint8_t kUvcVsProbeCtrl        = 0x01u;
inline constexpr uint8_t kUvcVsCommitCtrl       = 0x02u;

/* UVC 1.1 Payload Header Flags (bmHeaderInfo) */
inline constexpr uint8_t kUvcHdrFid = 1u << 0; /* Frame ID (toggled per frame) */
inline constexpr uint8_t kUvcHdrEof = 1u << 1; /* End of Frame */
inline constexpr uint8_t kUvcHdrPts = 1u << 2; /* Presentation Time Stamp present */
inline constexpr uint8_t kUvcHdrScr = 1u << 3; /* Source Clock Reference present */
inline constexpr uint8_t kUvcHdrEoh = 1u << 7; /* End of Header */
inline constexpr uint32_t kUvcPayloadHdrLen = 12u;

/* USB 2.0 Standard Setup Packet (matches StandardUSB::DeviceRequest binary layout) */
struct __attribute__((packed)) UsbSetupPacket {
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
};
static_assert(sizeof(UsbSetupPacket) == 8u);

/* UVC 1.1 VideoStreaming Probe/Commit Control Payload (exact 26 bytes, UVC 1.1 Table 4-47) */
struct __attribute__((packed)) UvcStreamingControl {
    uint16_t bmHint;
    uint8_t  bFormatIndex;
    uint8_t  bFrameIndex;
    uint32_t dwFrameInterval;
    uint16_t wKeyFrameRate;
    uint16_t wPFrameRate;
    uint16_t wCompQuality;
    uint16_t wCompWindowSize;
    uint16_t wDelay;
    uint32_t dwMaxVideoFrameSize;
    uint32_t dwMaxPayloadTransferSize;
};
static_assert(sizeof(UvcStreamingControl) == 26u);

/* Supported UVC uncompressed YUY2 frame formats */
struct UvcFrameSpec {
    uint8_t  frame_index;  /* 1-based UVC bFrameIndex */
    uint16_t width;
    uint16_t height;
    uint32_t frame_bytes;  /* width * height * 2 (YUY2 16 bpp) */
    uint32_t bit_rate;     /* frame_bytes * 8 * 30 */
    uint32_t interval_100ns;
    bool     half_res;     /* false = 1:1 1280x720, true = 2x2 half-res 640x360 */
};

inline constexpr uint32_t kUvcNumFrames = 2u;
inline constexpr UvcFrameSpec kUvcFrames[kUvcNumFrames] = {
    { 1u, 1280u, 720u, 1280u * 720u * 2u, 1280u * 720u * 16u * 30u, kUvcDefaultInterval, false },
    { 2u,  640u, 360u,  640u * 360u * 2u,  640u * 360u * 16u * 30u, kUvcDefaultInterval, true  },
};

/* =========================================================================
 * 2. Complete UVC 1.1 USB 2.0 High-Speed Descriptor Set (201-byte Config Tree)
 * ========================================================================= */
inline constexpr uint16_t kUvcVcTotalLen     = 13u + 18u + 12u + 9u;            /*  52 bytes */
inline constexpr uint16_t kUvcVsTotalLen     = 14u + 27u + 30u + 30u + 6u;      /* 107 bytes */
inline constexpr uint16_t kUvcConfigTotalLen = 9u + 8u + 9u + kUvcVcTotalLen +
                                               9u + kUvcVsTotalLen + 7u;        /* 201 bytes */

struct UvcDescriptorSet {
    uint8_t device[18];
    uint8_t qualifier[10];
    uint8_t config[kUvcConfigTotalLen];
};

inline constexpr uint8_t lo8(uint32_t v) noexcept { return static_cast<uint8_t>(v & 0xFFu); }
inline constexpr uint8_t b1(uint32_t v) noexcept  { return static_cast<uint8_t>((v >> 8) & 0xFFu); }
inline constexpr uint8_t b2(uint32_t v) noexcept  { return static_cast<uint8_t>((v >> 16) & 0xFFu); }
inline constexpr uint8_t b3(uint32_t v) noexcept  { return static_cast<uint8_t>((v >> 24) & 0xFFu); }

inline constexpr UvcDescriptorSet build_uvc_descriptors(uint32_t cam_port) noexcept {
    const uint16_t pid = static_cast<uint16_t>(kUsbProductIdCamBase + (cam_port & 0xFFu));
    const auto &f1 = kUvcFrames[0];
    const auto &f2 = kUvcFrames[1];

    UvcDescriptorSet d{
        /* 18-byte USB 2.0 HS IAD Composite Device Descriptor */
        {
            18u, kUsbDescDevice,
            0x00u, 0x02u,                /* bcdUSB = 2.00 */
            0xEFu, 0x02u, 0x01u,         /* Miscellaneous / Common Class / IAD */
            64u,                         /* bMaxPacketSize0 = 64 */
            lo8(kUsbVendorIdPi5), b1(kUsbVendorIdPi5),
            lo8(pid), b1(pid),
            0x00u, 0x01u,                /* bcdDevice = 1.00 */
            1u, 2u, 3u,                  /* iManufacturer, iProduct, iSerialNumber */
            1u,                          /* bNumConfigurations */
        },
        /* 10-byte Device Qualifier Descriptor */
        {
            10u, kUsbDescDeviceQualifier,
            0x00u, 0x02u,
            0xEFu, 0x02u, 0x01u,
            64u,
            1u,
            0u,
        },
        /* 201-byte Configuration + IAD + VC + VS + Bulk IN EP Descriptor Tree */
        {
            /* [0..8] Configuration Descriptor (9 B) */
            9u, kUsbDescConfiguration,
            lo8(kUvcConfigTotalLen), b1(kUvcConfigTotalLen),
            2u,                          /* bNumInterfaces (0=VC, 1=VS) */
            1u,                          /* bConfigurationValue */
            0u,                          /* iConfiguration */
            0x80u,                       /* bmAttributes: Bus powered */
            50u,                         /* bMaxPower: 100 mA */

            /* [9..16] Interface Association Descriptor (8 B) */
            8u, kUsbDescIad,
            0u,                          /* bFirstInterface */
            2u,                          /* bInterfaceCount */
            0x0Eu,                       /* bFunctionClass: CC_VIDEO */
            0x03u,                       /* bFunctionSubClass: SC_VIDEO_INTERFACE_COLLECTION */
            0x00u,                       /* bFunctionProtocol */
            2u,                          /* iFunction */

            /* [17..25] Interface 0: VideoControl (9 B) */
            9u, kUsbDescInterface,
            0u, 0u, 0u,                  /* bInterfaceNumber=0, Alt=0, bNumEndpoints=0 */
            0x0Eu, 0x01u, 0x00u,         /* CC_VIDEO / SC_VIDEOCONTROL / PC_PROTOCOL_UNDEFINED */
            2u,                          /* iInterface */

            /* [26..38] CS_INTERFACE: VC_HEADER (13 B) */
            13u, kUsbDescCsInterface, 0x01u,
            0x10u, 0x01u,                /* bcdUVC = 1.10 */
            lo8(kUvcVcTotalLen), b1(kUvcVcTotalLen),
            lo8(kUvcClockFreqHz), b1(kUvcClockFreqHz), b2(kUvcClockFreqHz), b3(kUvcClockFreqHz),
            1u,                          /* bInCollection */
            1u,                          /* baInterfaceNr(1) = Interface 1 */

            /* [39..56] CS_INTERFACE: VC_INPUT_TERMINAL (ITT_CAMERA, 18 B) */
            18u, kUsbDescCsInterface, 0x02u,
            kUvcEntityCameraTerm,        /* bTerminalID = 1 */
            0x01u, 0x02u,                /* wTerminalType = 0x0201 (ITT_CAMERA) */
            0x00u, 0x00u,                /* bAssocTerminal, iTerminal */
            0x00u, 0x00u,                /* wObjectiveFocalLengthMin */
            0x00u, 0x00u,                /* wObjectiveFocalLengthMax */
            0x00u, 0x00u,                /* wOcularFocalLength */
            3u,                          /* bControlSize = 3 */
            0x0Au, 0x00u, 0x00u,         /* bmControls: AE Mode (bit1) + Exposure Time Abs (bit3) */

            /* [57..68] CS_INTERFACE: VC_PROCESSING_UNIT (12 B) */
            12u, kUsbDescCsInterface, 0x05u,
            kUvcEntityProcUnit,          /* bUnitID = 2 */
            kUvcEntityCameraTerm,        /* bSourceID = 1 */
            0x00u, 0x00u,                /* wMaxMultiplier */
            2u,                          /* bControlSize = 2 */
            0x01u, 0x02u,                /* bmControls: Brightness (bit0) + Gain (bit9) */
            0x00u,                       /* iProcessing */
            0x00u,                       /* bmVideoStandards (UVC 1.1) */

            /* [69..77] CS_INTERFACE: VC_OUTPUT_TERMINAL (TT_STREAMING, 9 B) */
            9u, kUsbDescCsInterface, 0x03u,
            kUvcEntityOutTerm,           /* bTerminalID = 3 */
            0x01u, 0x01u,                /* wTerminalType = 0x0101 (TT_STREAMING) */
            0x00u,                       /* bAssocTerminal */
            kUvcEntityProcUnit,          /* bSourceID = 2 */
            0x00u,                       /* iTerminal */

            /* [78..86] Interface 1: VideoStreaming Alt 0 (Bulk IN, 9 B) */
            9u, kUsbDescInterface,
            1u, 0u, 1u,                  /* bInterfaceNumber=1, Alt=0, bNumEndpoints=1 */
            0x0Eu, 0x02u, 0x00u,         /* CC_VIDEO / SC_VIDEOSTREAMING */
            2u,                          /* iInterface */

            /* [87..100] CS_INTERFACE: VS_INPUT_HEADER (14 B) */
            14u, kUsbDescCsInterface, 0x01u,
            1u,                          /* bNumFormats = 1 */
            lo8(kUvcVsTotalLen), b1(kUvcVsTotalLen),
            kUvcBulkInEpAddr,            /* bEndpointAddress = 0x81 */
            0x00u,                       /* bmInfo */
            kUvcEntityOutTerm,           /* bTerminalLink = 3 */
            0x00u,                       /* bStillCaptureMethod */
            0x00u, 0x00u,                /* bTriggerSupport, bTriggerUsage */
            1u,                          /* bControlSize = 1 */
            0x00u,                       /* bmaControls(1) */

            /* [101..127] CS_INTERFACE: VS_FORMAT_UNCOMPRESSED YUY2 (27 B) */
            27u, kUsbDescCsInterface, 0x04u,
            1u,                          /* bFormatIndex = 1 */
            kUvcNumFrames,               /* bNumFrameDescriptors = 2 */
            /* GUID YUY2: 32595559-0000-0010-8000-00AA00389B71 */
            0x59u, 0x55u, 0x59u, 0x32u, 0x00u, 0x00u, 0x10u, 0x00u,
            0x80u, 0x00u, 0x00u, 0xAAu, 0x00u, 0x38u, 0x9Bu, 0x71u,
            16u,                         /* bBitsPerPixel = 16 */
            1u,                          /* bDefaultFrameIndex = 1 (1280x720) */
            0u, 0u,                      /* bAspectRatioX, bAspectRatioY */
            0x00u,                       /* bmInterlaceFlags */
            0x00u,                       /* bCopyProtect */

            /* [128..157] CS_INTERFACE: VS_FRAME_UNCOMPRESSED #1 (1280x720@30, 30 B) */
            30u, kUsbDescCsInterface, 0x05u,
            f1.frame_index,
            0x00u,                       /* bmCapabilities */
            lo8(f1.width), b1(f1.width),
            lo8(f1.height), b1(f1.height),
            lo8(f1.bit_rate), b1(f1.bit_rate), b2(f1.bit_rate), b3(f1.bit_rate),
            lo8(f1.bit_rate), b1(f1.bit_rate), b2(f1.bit_rate), b3(f1.bit_rate),
            lo8(f1.frame_bytes), b1(f1.frame_bytes), b2(f1.frame_bytes), b3(f1.frame_bytes),
            lo8(f1.interval_100ns), b1(f1.interval_100ns), b2(f1.interval_100ns), b3(f1.interval_100ns),
            1u,                          /* bFrameIntervalType: 1 discrete interval */
            lo8(f1.interval_100ns), b1(f1.interval_100ns), b2(f1.interval_100ns), b3(f1.interval_100ns),

            /* [158..187] CS_INTERFACE: VS_FRAME_UNCOMPRESSED #2 (640x360@30, 30 B) */
            30u, kUsbDescCsInterface, 0x05u,
            f2.frame_index,
            0x00u,
            lo8(f2.width), b1(f2.width),
            lo8(f2.height), b1(f2.height),
            lo8(f2.bit_rate), b1(f2.bit_rate), b2(f2.bit_rate), b3(f2.bit_rate),
            lo8(f2.bit_rate), b1(f2.bit_rate), b2(f2.bit_rate), b3(f2.bit_rate),
            lo8(f2.frame_bytes), b1(f2.frame_bytes), b2(f2.frame_bytes), b3(f2.frame_bytes),
            lo8(f2.interval_100ns), b1(f2.interval_100ns), b2(f2.interval_100ns), b3(f2.interval_100ns),
            1u,
            lo8(f2.interval_100ns), b1(f2.interval_100ns), b2(f2.interval_100ns), b3(f2.interval_100ns),

            /* [188..193] CS_INTERFACE: VS_COLORFORMAT (6 B) */
            6u, kUsbDescCsInterface, 0x0Du,
            1u,                          /* bColorPrimaries: BT.709 / sRGB */
            1u,                          /* bTransferCharacteristics: BT.709 */
            4u,                          /* bMatrixCoefficients: SMPTE 170M (BT.601) */

            /* [194..200] Endpoint Descriptor: Bulk IN EP 0x81 (7 B) */
            7u, kUsbDescEndpoint,
            kUvcBulkInEpAddr,
            0x02u,                       /* bmAttributes: Bulk */
            lo8(kUvcBulkMaxPacket), b1(kUvcBulkMaxPacket),
            0u,                          /* bInterval */
        },
    };
    return d;
}

/* Build UTF-16LE USB String Descriptor from ASCII string into out_buf (returns byte length). */
inline uint32_t build_usb_string_desc(const char *ascii, uint8_t *out_buf, uint32_t cap) noexcept {
    if (!ascii || !out_buf || cap < 2u) return 0u;
    uint32_t n = 0u;
    while (ascii[n] != '\0' && (2u + (n + 1u) * 2u) <= cap && n < 120u) {
        out_buf[2u + n * 2u] = static_cast<uint8_t>(ascii[n]);
        out_buf[2u + n * 2u + 1u] = 0u;
        ++n;
    }
    const uint32_t total = 2u + n * 2u;
    out_buf[0] = static_cast<uint8_t>(total);
    out_buf[1] = kUsbDescString;
    return total;
}

/* =========================================================================
 * 3. UVC 1.1 EP0 Control Request State Machine
 * ========================================================================= */
enum class Ep0Result : uint32_t {
    Ok = 0,
    Stall = 1,
};

struct UvcControlSideEffects {
    bool commit_changed = false;
    uint8_t committed_frame_index = 1u;
    bool exposure_changed = false;
    uint32_t exposure_100us = 166u;
    bool ae_mode_changed = false;
    bool ae_auto = true;
    bool gain_changed = false;
    uint16_t gain_x100 = 100u;
};

struct UvcDeviceState {
    uint32_t cam_port = 0u;
    UvcDescriptorSet desc{};
    const char *product_str = "Raspberry Pi Camera";
    const char *serial_str = "PI5-CAM0";
    uint8_t configuration = 0u;
    uint8_t vs_alt_setting = 0u;
    uint8_t last_error_code = 0u;

    /* Streaming probe & commit controls */
    UvcStreamingControl probe{};
    UvcStreamingControl commit{};
    bool committed = false;

    /* VideoControl camera/processing unit controls */
    uint8_t  ae_mode = 0x02u;          /* 0x02 = Auto, 0x01 = Manual */
    uint32_t exposure_100us = 166u;    /* 16.6 ms default (~1/60s), range [1..330] */
    int16_t  brightness = 0;           /* [-64..+64] Y-offset */
    uint16_t gain_x100 = 100u;         /* [100..1067] -> 1.00x..10.67x */

    void init(uint32_t port, const char *prod, const char *ser) noexcept {
        cam_port = port;
        static constexpr UvcDescriptorSet kBase = build_uvc_descriptors(0u);
        const auto *src = reinterpret_cast<const uint8_t *>(&kBase);
        auto *dst = reinterpret_cast<volatile uint8_t *>(&desc);
        for (size_t i = 0; i < sizeof(UvcDescriptorSet); ++i) {
            dst[i] = src[i];
        }
        const uint16_t pid = static_cast<uint16_t>(kUsbProductIdCamBase + (port & 0xFFu));
        desc.device[10] = lo8(pid);
        desc.device[11] = b1(pid);
        product_str = prod ? prod : "Raspberry Pi Camera";
        serial_str = ser ? ser : "PI5-CAM0";
        configuration = 0u;
        vs_alt_setting = 0u;
        last_error_code = 0u;
        ae_mode = 0x02u;
        exposure_100us = 166u;
        brightness = 0;
        gain_x100 = 100u;
        committed = false;
        make_default_ctrl(probe, 1u);
        commit = probe;
    }

    static const UvcFrameSpec &frame_for_index(uint8_t idx) noexcept {
        return (idx == 2u) ? kUvcFrames[1] : kUvcFrames[0];
    }

    static void make_default_ctrl(UvcStreamingControl &c, uint8_t frame_idx) noexcept {
        const auto &f = frame_for_index(frame_idx);
        c = {};
        c.bmHint = 0x0001u; /* dwFrameInterval */
        c.bFormatIndex = 1u;
        c.bFrameIndex = f.frame_index;
        c.dwFrameInterval = f.interval_100ns;
        c.wDelay = 33u; /* ~1 frame latency ms */
        c.dwMaxVideoFrameSize = f.frame_bytes;
        c.dwMaxPayloadTransferSize = kUvcMaxPayloadBytes;
    }

    static void sanitize_ctrl(UvcStreamingControl &c) noexcept {
        const uint8_t fidx = (c.bFrameIndex == 2u) ? 2u : 1u;
        const auto &f = frame_for_index(fidx);
        c.bFormatIndex = 1u;
        c.bFrameIndex = f.frame_index;
        c.dwFrameInterval = f.interval_100ns;
        c.wDelay = 33u;
        c.dwMaxVideoFrameSize = f.frame_bytes;
        c.dwMaxPayloadTransferSize = kUvcMaxPayloadBytes;
    }

    /* Handle one EP0 control request.
     * For IN requests: writes response into data[0..min(data_cap, setup.wLength)-1] and sets out_len.
     * For OUT requests: reads setup.wLength bytes from data[] and populates side_effects. */
    Ep0Result handle_ep0(const UsbSetupPacket &s, uint8_t *data, uint32_t data_cap,
                         uint32_t &out_len, UvcControlSideEffects &fx) noexcept {
        out_len = 0u;
        fx = {};
        const uint8_t req_type = (s.bmRequestType >> 5) & 0x3u;
        const bool is_in = (s.bmRequestType & 0x80u) != 0u;

        auto reply_bytes = [&](const void *src, uint32_t len) noexcept -> Ep0Result {
            if (!is_in) return Ep0Result::Stall;
            uint32_t n = (len < s.wLength) ? len : s.wLength;
            if (n > data_cap) n = data_cap;
            if (n > 0u && (!data || !src)) return Ep0Result::Stall;
            const auto *sb = static_cast<const uint8_t *>(src);
            for (uint32_t i = 0; i < n; ++i) data[i] = sb[i];
            out_len = n;
            return Ep0Result::Ok;
        };

        /* --- Standard USB 2.0 requests --- */
        if (req_type == 0u) {
            switch (s.bRequest) {
                case kUsbReqGetStatus: {
                    const uint8_t z[2] = {0u, 0u};
                    return reply_bytes(z, 2u);
                }
                case kUsbReqClearFeature:
                case kUsbReqSetFeature:
                case kUsbReqSetAddress:
                    return Ep0Result::Ok;
                case kUsbReqGetDescriptor: {
                    const uint8_t dtype = static_cast<uint8_t>(s.wValue >> 8);
                    const uint8_t didx  = static_cast<uint8_t>(s.wValue & 0xFFu);
                    if (dtype == kUsbDescDevice) {
                        return reply_bytes(desc.device, sizeof(desc.device));
                    }
                    if (dtype == kUsbDescDeviceQualifier) {
                        return reply_bytes(desc.qualifier, sizeof(desc.qualifier));
                    }
                    if (dtype == kUsbDescConfiguration && didx == 0u) {
                        return reply_bytes(desc.config, sizeof(desc.config));
                    }
                    if (dtype == kUsbDescString) {
                        uint8_t sbuf[128];
                        if (didx == 0u) {
                            const uint8_t lang[4] = {4u, kUsbDescString, 0x09u, 0x04u};
                            return reply_bytes(lang, 4u);
                        }
                        const char *str = (didx == 1u) ? "Raspberry Pi"
                                        : (didx == 2u) ? product_str
                                        : (didx == 3u) ? serial_str
                                                       : nullptr;
                        if (!str) return Ep0Result::Stall;
                        const uint32_t slen = build_usb_string_desc(str, sbuf, sizeof(sbuf));
                        return reply_bytes(sbuf, slen);
                    }
                    return Ep0Result::Stall;
                }
                case kUsbReqGetConfiguration:
                    return reply_bytes(&configuration, 1u);
                case kUsbReqSetConfiguration:
                    if ((s.wValue & 0xFFu) > 1u) return Ep0Result::Stall;
                    configuration = static_cast<uint8_t>(s.wValue & 0xFFu);
                    return Ep0Result::Ok;
                case kUsbReqGetInterface: {
                    const uint8_t alt = ((s.wIndex & 0xFFu) == 1u) ? vs_alt_setting : 0u;
                    return reply_bytes(&alt, 1u);
                }
                case kUsbReqSetInterface:
                    if ((s.wIndex & 0xFFu) == 1u && (s.wValue & 0xFFu) == 0u) {
                        vs_alt_setting = 0u;
                        return Ep0Result::Ok;
                    }
                    if ((s.wIndex & 0xFFu) == 0u && (s.wValue & 0xFFu) == 0u) {
                        return Ep0Result::Ok;
                    }
                    return Ep0Result::Stall;
                default:
                    return Ep0Result::Stall;
            }
        }

        /* --- UVC 1.1 Class-Specific Interface Requests (type == 1) --- */
        if (req_type != 1u) return Ep0Result::Stall;

        const uint8_t iface  = static_cast<uint8_t>(s.wIndex & 0xFFu);
        const uint8_t entity = static_cast<uint8_t>((s.wIndex >> 8) & 0xFFu);
        const uint8_t cs     = static_cast<uint8_t>((s.wValue >> 8) & 0xFFu);

        /* Interface 1: VideoStreaming (VS_PROBE / VS_COMMIT) */
        if (iface == 1u && (cs == kUvcVsProbeCtrl || cs == kUvcVsCommitCtrl)) {
            if (s.bRequest == kUvcSetCur) {
                if (is_in || !data || s.wLength < 26u || data_cap < 26u) {
                    last_error_code = 0x04u; /* Out of range */
                    return Ep0Result::Stall;
                }
                UvcStreamingControl req{};
                auto *dst = reinterpret_cast<uint8_t *>(&req);
                for (uint32_t i = 0; i < sizeof(req); ++i) dst[i] = data[i];
                sanitize_ctrl(req);
                if (cs == kUvcVsProbeCtrl) {
                    probe = req;
                } else {
                    commit = req;
                    probe = req;
                    committed = true;
                    fx.commit_changed = true;
                    fx.committed_frame_index = commit.bFrameIndex;
                }
                out_len = 26u;
                last_error_code = 0u;
                return Ep0Result::Ok;
            }
            if (s.bRequest == kUvcGetLen) {
                const uint16_t len = 26u;
                return reply_bytes(&len, 2u);
            }
            if (s.bRequest == kUvcGetInfo) {
                const uint8_t info = 0x03u; /* GET + SET supported */
                return reply_bytes(&info, 1u);
            }
            UvcStreamingControl resp{};
            if (s.bRequest == kUvcGetCur) {
                resp = (cs == kUvcVsCommitCtrl) ? commit : probe;
            } else if (s.bRequest == kUvcGetMin) {
                make_default_ctrl(resp, 1u);
            } else if (s.bRequest == kUvcGetMax) {
                make_default_ctrl(resp, 2u);
            } else if (s.bRequest == kUvcGetDef) {
                make_default_ctrl(resp, 1u);
            } else {
                last_error_code = 0x07u; /* Invalid request */
                return Ep0Result::Stall;
            }
            last_error_code = 0u;
            return reply_bytes(&resp, sizeof(resp));
        }

        /* Interface 0: VideoControl (VC error, Camera Terminal 1, Processing Unit 2) */
        if (iface == 0u) {
            if (entity == 0u && cs == kUvcVcReqErrorCodeCtrl && s.bRequest == kUvcGetCur) {
                return reply_bytes(&last_error_code, 1u);
            }
            /* Camera Terminal (ID = 1): AE Mode & Exposure Time Absolute */
            if (entity == kUvcEntityCameraTerm) {
                if (cs == kUvcCtAeModeCtrl) {
                    if (s.bRequest == kUvcSetCur) {
                        if (is_in || !data || s.wLength < 1u || data_cap < 1u) return Ep0Result::Stall;
                        const uint8_t v = data[0];
                        if (v != 0x01u && v != 0x02u) { last_error_code = 0x04u; return Ep0Result::Stall; }
                        ae_mode = v;
                        fx.ae_mode_changed = true;
                        fx.ae_auto = (ae_mode == 0x02u);
                        out_len = 1u;
                        return Ep0Result::Ok;
                    }
                    if (s.bRequest == kUvcGetInfo) { const uint8_t v = 0x03u; return reply_bytes(&v, 1u); }
                    if (s.bRequest == kUvcGetRes)  { const uint8_t v = 0x03u; return reply_bytes(&v, 1u); }
                    if (s.bRequest == kUvcGetDef)  { const uint8_t v = 0x02u; return reply_bytes(&v, 1u); }
                    if (s.bRequest == kUvcGetCur)  { return reply_bytes(&ae_mode, 1u); }
                    return Ep0Result::Stall;
                }
                if (cs == kUvcCtExposureAbsCtrl) {
                    if (s.bRequest == kUvcSetCur) {
                        if (is_in || !data || s.wLength < 4u || data_cap < 4u) return Ep0Result::Stall;
                        uint32_t v = static_cast<uint32_t>(data[0]) |
                                     (static_cast<uint32_t>(data[1]) << 8) |
                                     (static_cast<uint32_t>(data[2]) << 16) |
                                     (static_cast<uint32_t>(data[3]) << 24);
                        if (v < 1u) v = 1u;
                        if (v > 330u) v = 330u;
                        exposure_100us = v;
                        fx.exposure_changed = true;
                        fx.exposure_100us = v;
                        out_len = 4u;
                        return Ep0Result::Ok;
                    }
                    if (s.bRequest == kUvcGetInfo) { const uint8_t v = 0x03u; return reply_bytes(&v, 1u); }
                    const uint32_t val = (s.bRequest == kUvcGetCur) ? exposure_100us
                                       : (s.bRequest == kUvcGetMin) ? 1u
                                       : (s.bRequest == kUvcGetMax) ? 330u
                                       : (s.bRequest == kUvcGetRes) ? 1u
                                       : (s.bRequest == kUvcGetDef) ? 166u
                                                                    : 0xFFFFFFFFu;
                    if (val == 0xFFFFFFFFu) return Ep0Result::Stall;
                    return reply_bytes(&val, 4u);
                }
            }
            /* Processing Unit (ID = 2): Brightness & Gain */
            if (entity == kUvcEntityProcUnit) {
                if (cs == kUvcPuBrightnessCtrl) {
                    if (s.bRequest == kUvcSetCur) {
                        if (is_in || !data || s.wLength < 2u || data_cap < 2u) return Ep0Result::Stall;
                        int16_t v = static_cast<int16_t>(static_cast<uint16_t>(data[0]) |
                                                         (static_cast<uint16_t>(data[1]) << 8));
                        if (v < -64) v = -64;
                        if (v > 64) v = 64;
                        brightness = v;
                        out_len = 2u;
                        return Ep0Result::Ok;
                    }
                    if (s.bRequest == kUvcGetInfo) { const uint8_t v = 0x03u; return reply_bytes(&v, 1u); }
                    if (s.bRequest == kUvcGetCur)  { return reply_bytes(&brightness, 2u); }
                    if (s.bRequest == kUvcGetMin)  { const int16_t v = -64; return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetMax)  { const int16_t v =  64; return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetRes)  { const int16_t v =   1; return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetDef)  { const int16_t v =   0; return reply_bytes(&v, 2u); }
                    return Ep0Result::Stall;
                }
                if (cs == kUvcPuGainCtrl) {
                    if (s.bRequest == kUvcSetCur) {
                        if (is_in || !data || s.wLength < 2u || data_cap < 2u) return Ep0Result::Stall;
                        uint16_t v = static_cast<uint16_t>(data[0]) |
                                     (static_cast<uint16_t>(data[1]) << 8);
                        if (v < 100u) v = 100u;
                        if (v > 1067u) v = 1067u;
                        gain_x100 = v;
                        fx.gain_changed = true;
                        fx.gain_x100 = v;
                        out_len = 2u;
                        return Ep0Result::Ok;
                    }
                    if (s.bRequest == kUvcGetInfo) { const uint8_t v = 0x03u; return reply_bytes(&v, 1u); }
                    if (s.bRequest == kUvcGetCur)  { return reply_bytes(&gain_x100, 2u); }
                    if (s.bRequest == kUvcGetMin)  { const uint16_t v = 100u;  return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetMax)  { const uint16_t v = 1067u; return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetRes)  { const uint16_t v = 1u;    return reply_bytes(&v, 2u); }
                    if (s.bRequest == kUvcGetDef)  { const uint16_t v = 100u;  return reply_bytes(&v, 2u); }
                    return Ep0Result::Stall;
                }
            }
        }

        last_error_code = 0x06u; /* Invalid control */
        return Ep0Result::Stall;
    }
};

/* =========================================================================
 * 4. Bulk IN 12-Byte UVC 1.1 Payload Framer (FID/EOF + PTS/SCR)
 * ========================================================================= */
struct UvcPayloadFramer {
    uint8_t  fid = 0u;
    uint32_t frame_offset = 0u;
    uint32_t cur_pts = 0u;
    uint16_t sof_counter = 0u;
    uint64_t frames_sent = 0ULL;

    void reset() noexcept {
        fid = 0u;
        frame_offset = 0u;
        cur_pts = 0u;
        sof_counter = 0u;
        frames_sent = 0ULL;
    }

    /* Pack the next chunk of `frame_data[0..frame_len-1]` into `dst[0..dst_cap-1]`
     * with a 12-byte UVC 1.1 payload header. Returns total bytes written, and sets
     * `out_frame_finished = true` when EOF was emitted (and FID toggled for next frame). */
    uint32_t fill_bulk_packet(const uint8_t *frame_data, uint32_t frame_len,
                              uint8_t *dst, uint32_t dst_cap,
                              uint32_t clock_24mhz, uint16_t sof11,
                              bool &out_frame_finished) noexcept {
        out_frame_finished = false;
        if (!frame_data || !dst || frame_len == 0u || dst_cap <= kUvcPayloadHdrLen) return 0u;

        if (frame_offset == 0u) {
            cur_pts = clock_24mhz;
        }
        const uint32_t remaining = (frame_offset < frame_len) ? (frame_len - frame_offset) : 0u;
        const uint32_t max_payload = dst_cap - kUvcPayloadHdrLen;
        const uint32_t take = (remaining <= max_payload) ? remaining : max_payload;
        const bool is_eof = (frame_offset + take >= frame_len);

        /* 12-byte UVC 1.1 Payload Header */
        dst[0] = static_cast<uint8_t>(kUvcPayloadHdrLen);
        dst[1] = static_cast<uint8_t>(kUvcHdrEoh | kUvcHdrPts | kUvcHdrScr |
                                      (fid & kUvcHdrFid) | (is_eof ? kUvcHdrEof : 0u));
        dst[2] = lo8(cur_pts);
        dst[3] = b1(cur_pts);
        dst[4] = b2(cur_pts);
        dst[5] = b3(cur_pts);
        dst[6] = lo8(clock_24mhz);
        dst[7] = b1(clock_24mhz);
        dst[8] = b2(clock_24mhz);
        dst[9] = b3(clock_24mhz);
        const uint16_t sof = static_cast<uint16_t>(sof11 & 0x07FFu);
        dst[10] = lo8(sof);
        dst[11] = b1(sof);

        const uint8_t *src = frame_data + frame_offset;
        uint8_t *out = dst + kUvcPayloadHdrLen;
        for (uint32_t i = 0; i < take; ++i) out[i] = src[i];

        frame_offset += take;
        if (is_eof) {
            frame_offset = 0u;
            fid ^= 1u;
            ++frames_sent;
            out_frame_finished = true;
        }
        return kUvcPayloadHdrLen + take;
    }
};

/* =========================================================================
 * 5. Inline ISP: RGGB10 -> 1280x720 / 640x360 YUY2 + Mean-Luma AE & Gray-World AWB
 *    100% integer arithmetic (-mgeneral-regs-only safe, zero FP/NEON).
 * ========================================================================= */
struct IspStats {
    uint32_t mean_r = 0u;
    uint32_t mean_g = 0u;
    uint32_t mean_b = 0u;
    uint32_t mean_y = 0u;
    uint32_t samples = 0u;
};

struct IspSums {
    uint64_t r = 0ULL, g = 0ULL, b = 0ULL, y = 0ULL;
    uint32_t samples = 0u;

    void add(uint8_t red, uint8_t green, uint8_t blue, uint8_t luma) noexcept {
        r += red;
        g += green;
        b += blue;
        y += luma;
        ++samples;
    }
    IspStats means() const noexcept {
        if (samples == 0u) return {};
        return {static_cast<uint32_t>(r / samples), static_cast<uint32_t>(g / samples),
                static_cast<uint32_t>(b / samples), static_cast<uint32_t>(y / samples), samples};
    }
};

struct AeAwbController {
    /* Current state */
    uint32_t exposure_lines = 880u; /* ~16.6 ms at IMX219 VTS=1763 */
    uint32_t gain_x256 = 256u;      /* 1.0x */
    uint32_t r_gain_x256 = 256u;    /* AWB red gain (8.8 fixed point) */
    uint32_t b_gain_x256 = 256u;    /* AWB blue gain (8.8 fixed point) */
    uint32_t frame_count = 0u;
    bool     ae_enabled = true;

    void reset(uint16_t vts = 1763u) noexcept {
        exposure_lines = imx219_clamp_exposure(vts / 2u, vts);
        gain_x256 = 256u;
        r_gain_x256 = 256u;
        b_gain_x256 = 256u;
        frame_count = 0u;
        ae_enabled = true;
    }

    /* Update AE/AWB every 4 frames; returns true if sensor exposure/gain changed. */
    bool update(const IspStats &st, uint16_t vts, bool &exp_changed, bool &gain_changed) noexcept {
        exp_changed = false;
        gain_changed = false;
        if (st.samples == 0u) return false;
        ++frame_count;
        if ((frame_count & 3u) != 0u) return false;

        /* 1. Gray-World AWB (damped IIR, skip dark/saturated scenes) */
        if (st.mean_g >= 16u && st.mean_g <= 235u) {
            if (st.mean_r >= 8u) {
                uint32_t target_r = (st.mean_g * 256u) / st.mean_r;
                if (target_r < 140u) target_r = 140u;
                if (target_r > 480u) target_r = 480u;
                r_gain_x256 = (r_gain_x256 * 3u + target_r + 2u) >> 2;
            }
            if (st.mean_b >= 8u) {
                uint32_t target_b = (st.mean_g * 256u) / st.mean_b;
                if (target_b < 140u) target_b = 140u;
                if (target_b > 480u) target_b = 480u;
                b_gain_x256 = (b_gain_x256 * 3u + target_b + 2u) >> 2;
            }
        }

        /* 2. Mean-Luma AE (target Y = 124, deadband [112..136]) */
        if (!ae_enabled) return false;
        const uint32_t y = st.mean_y;
        if (y >= 112u && y <= 136u) return false;

        const uint32_t max_exp = imx219_clamp_exposure(vts, vts);
        const uint32_t min_exp = 10u;
        const uint32_t old_exp = exposure_lines;
        const uint32_t old_gain = gain_x256;

        /* Compute total exposure product = exposure_lines * gain_x256, damped 1/2 step */
        const uint32_t safe_y = (y < 8u) ? 8u : y;
        uint32_t cur_ev = exposure_lines * gain_x256;
        uint32_t target_ev = (cur_ev / safe_y) * 124u;
        /* Limit step to [0.70x .. 1.45x] per update to prevent oscillation */
        const uint32_t lo_ev = (cur_ev * 70u) / 100u;
        const uint32_t hi_ev = (cur_ev * 145u) / 100u;
        if (target_ev < lo_ev) target_ev = lo_ev;
        if (target_ev > hi_ev) target_ev = hi_ev;
        const uint32_t next_ev = (cur_ev + target_ev) >> 1;

        /* Split EV: prefer exposure up to max_exp before raising analog gain */
        const uint32_t max_exp_ev = max_exp * 256u;
        if (next_ev <= max_exp_ev) {
            uint32_t new_exp = next_ev / 256u;
            if (new_exp < min_exp) new_exp = min_exp;
            if (new_exp > max_exp) new_exp = max_exp;
            exposure_lines = new_exp;
            gain_x256 = 256u;
        } else {
            exposure_lines = max_exp;
            uint32_t new_gain = next_ev / max_exp;
            if (new_gain < 256u) new_gain = 256u;
            if (new_gain > 2048u) new_gain = 2048u; /* Cap auto-gain at 8.0x */
            gain_x256 = new_gain;
        }

        exp_changed = (exposure_lines != old_exp);
        gain_changed = (gain_x256 != old_gain);
        return exp_changed || gain_changed;
    }
};

/* Convert UVC exposure_100us (1..330) to IMX219 coarse integration lines (for 30 fps VTS=1763). */
inline constexpr uint32_t uvc_exposure_100us_to_lines(uint32_t exp_100us, uint16_t vts = 1763u) noexcept {
    /* 1 frame = 333.3 * 100us = vts lines -> lines = exp_100us * vts / 333 */
    const uint32_t lines = (exp_100us * static_cast<uint32_t>(vts)) / 333u;
    return imx219_clamp_exposure(lines, vts);
}

inline constexpr uint8_t white_balance(uint8_t raw, uint32_t gain_x256) noexcept {
    return clamp_u8(static_cast<int32_t>((static_cast<uint32_t>(raw) * gain_x256 + 128u) >> 8));
}

/* Full-resolution RGGB10-packed -> YUY2 (1:1, e.g. 1280x720 -> 1280x720) with inline AWB +
 * brightness + subsampled AE/AWB stats accumulation. */
inline bool debayer_rggb10_packed_to_yuy2_isp(const uint8_t *src, uint32_t src_stride,
                                              uint32_t w, uint32_t h,
                                              uint8_t *dst_yuy2, uint32_t dst_stride,
                                              uint32_t r_gain_x256, uint32_t b_gain_x256,
                                              int32_t brightness, IspStats &out_stats) noexcept {
    out_stats = {};
    if (!src || !dst_yuy2 || (w & 3u) != 0u || (h & 1u) != 0u || w < 4u || h < 2u ||
        dst_stride < w * 2u) {
        return false;
    }
    IspSums sums;

    for (uint32_t y = 0; y < h; y += 2u) {
        const uint8_t *r0 = src + y * src_stride;
        const uint8_t *r1 = src + (y + 1u) * src_stride;
        uint8_t *o0 = dst_yuy2 + y * dst_stride;
        uint8_t *o1 = dst_yuy2 + (y + 1u) * dst_stride;
        const bool sample_row = ((y & 14u) == 0u);

        for (uint32_t x = 0; x < w; x += 4u) {
            const uint32_t grp = (x >> 2) * 5u;
            for (uint32_t q = 0; q < 2u; ++q) {
                const uint32_t px = x + q * 2u;
                const uint8_t raw_r  = r0[grp + q * 2u + 0u];
                const uint8_t raw_gr = r0[grp + q * 2u + 1u];
                const uint8_t raw_gb = r1[grp + q * 2u + 0u];
                const uint8_t raw_b  = r1[grp + q * 2u + 1u];
                const uint8_t raw_g  = static_cast<uint8_t>((static_cast<uint32_t>(raw_gr) + raw_gb) >> 1);

                /* Apply integer AWB gains */
                const uint8_t r_wb = white_balance(raw_r, r_gain_x256);
                const uint8_t b_wb = white_balance(raw_b, b_gain_x256);

                uint8_t y00, u0, v0, y01, u1, v1, y10, u2, v2, y11, u3, v3;
                rgb8_to_bt601(r_wb, raw_g,  b_wb, y00, u0, v0);
                rgb8_to_bt601(r_wb, raw_gr, b_wb, y01, u1, v1);
                rgb8_to_bt601(r_wb, raw_gb, b_wb, y10, u2, v2);
                rgb8_to_bt601(r_wb, raw_g,  b_wb, y11, u3, v3);

                if (brightness != 0) {
                    y00 = clamp_u8(static_cast<int32_t>(y00) + brightness);
                    y01 = clamp_u8(static_cast<int32_t>(y01) + brightness);
                    y10 = clamp_u8(static_cast<int32_t>(y10) + brightness);
                    y11 = clamp_u8(static_cast<int32_t>(y11) + brightness);
                }

                const uint8_t u_top = static_cast<uint8_t>((static_cast<uint32_t>(u0) + u1) >> 1);
                const uint8_t v_top = static_cast<uint8_t>((static_cast<uint32_t>(v0) + v1) >> 1);
                const uint8_t u_bot = static_cast<uint8_t>((static_cast<uint32_t>(u2) + u3) >> 1);
                const uint8_t v_bot = static_cast<uint8_t>((static_cast<uint32_t>(v2) + v3) >> 1);

                o0[px * 2u + 0u] = y00;
                o0[px * 2u + 1u] = u_top;
                o0[px * 2u + 2u] = y01;
                o0[px * 2u + 3u] = v_top;

                o1[px * 2u + 0u] = y10;
                o1[px * 2u + 1u] = u_bot;
                o1[px * 2u + 2u] = y11;
                o1[px * 2u + 3u] = v_bot;

                if (sample_row && ((px & 14u) == 0u)) sums.add(raw_r, raw_g, raw_b, y00);
            }
        }
    }
    out_stats = sums.means();
    return true;
}

/* RGGB10-packed -> YUY2 at half the width and height, one pixel per 2x2 quad, with the same
 * AWB, brightness and AE/AWB stats as at full resolution. */
inline bool debayer_rggb10_packed_half_to_yuy2_isp(const uint8_t *src, uint32_t src_stride,
                                                   uint32_t src_w, uint32_t src_h,
                                                   uint8_t *dst_yuy2, uint32_t dst_stride,
                                                   uint32_t r_gain_x256, uint32_t b_gain_x256,
                                                   int32_t brightness, IspStats &out_stats) noexcept {
    out_stats = {};
    if (!src || !dst_yuy2 || (src_w & 3u) != 0u || (src_h & 1u) != 0u || src_w < 4u || src_h < 2u ||
        dst_stride < src_w) {
        return false;
    }
    IspSums sums;

    for (uint32_t y = 0; y < src_h; y += 2u) {
        const uint8_t *r0 = src + y * src_stride;
        const uint8_t *r1 = r0 + src_stride;
        uint8_t *out = dst_yuy2 + (y >> 1) * dst_stride;

        for (uint32_t x = 0; x < src_w; x += 4u) {
            const uint32_t grp = (x >> 2) * 5u;
            uint8_t luma[2], u[2], v[2];
            for (uint32_t q = 0; q < 2u; ++q) {
                const uint8_t raw_r = r0[grp + q * 2u];
                const uint8_t raw_g = static_cast<uint8_t>((static_cast<uint32_t>(r0[grp + q * 2u + 1u]) +
                                                            r1[grp + q * 2u]) >> 1);
                const uint8_t raw_b = r1[grp + q * 2u + 1u];
                rgb8_to_bt601(white_balance(raw_r, r_gain_x256), raw_g, white_balance(raw_b, b_gain_x256),
                              luma[q], u[q], v[q]);
                luma[q] = clamp_u8(static_cast<int32_t>(luma[q]) + brightness);
                if (((y | (x + q * 2u)) & 14u) == 0u) sums.add(raw_r, raw_g, raw_b, luma[q]);
            }
            out[x + 0u] = luma[0];
            out[x + 1u] = static_cast<uint8_t>((static_cast<uint32_t>(u[0]) + u[1]) >> 1);
            out[x + 2u] = luma[1];
            out[x + 3u] = static_cast<uint8_t>((static_cast<uint32_t>(v[0]) + v[1]) >> 1);
        }
    }
    out_stats = sums.means();
    return true;
}

/* Generate an animated SMPTE color-bar YUY2 frame (warm-up fallback before 1st live CSI-2 FE). */
inline void fill_yuy2_colorbars(uint8_t *dst_yuy2, uint32_t w, uint32_t h, uint32_t frame_num) noexcept {
    static constexpr uint8_t kBars[8][3] = {
        {235u, 128u, 128u}, /* White */
        {210u,  16u, 146u}, /* Yellow */
        {170u, 166u,  16u}, /* Cyan */
        {145u,  54u,  34u}, /* Green */
        {106u, 202u, 222u}, /* Magenta */
        { 81u,  90u, 240u}, /* Red */
        { 41u, 240u, 110u}, /* Blue */
        { 16u, 128u, 128u}, /* Black */
    };
    const uint32_t bar_w = (w >= 8u) ? (w / 8u) : 1u;
    const uint32_t shift = (frame_num * 4u) % w;
    for (uint32_t y = 0; y < h; ++y) {
        uint8_t *row = dst_yuy2 + y * w * 2u;
        for (uint32_t x = 0; x < w; x += 2u) {
            const uint32_t idx = (((x + shift) % w) / bar_w) & 7u;
            row[x * 2u + 0u] = kBars[idx][0];
            row[x * 2u + 1u] = kBars[idx][1];
            row[x * 2u + 2u] = kBars[idx][0];
            row[x * 2u + 3u] = kBars[idx][2];
        }
    }
}

/* A raw sensor frame, or null if none arrived in time. */
struct RawFrame {
    const uint8_t *bytes;
    uint32_t stride, width, height;
};

struct PictureFormat {
    uint32_t width, height;
    bool half_res;
    uint32_t r_gain_x256, b_gain_x256;
    int32_t brightness;
};

/* Write the next picture to yuy2, which still holds the previous one. A missing sensor frame
 * repeats that picture. The color bars only show until the sensor delivers its first frame. */
inline bool next_picture(const RawFrame &raw, const PictureFormat &f, uint8_t *yuy2, bool had_live,
                         uint32_t &bars_num, IspStats &stats) noexcept {
    const uint32_t scale = f.half_res ? 2u : 1u;
    if (raw.bytes && raw.width == f.width * scale && raw.height == f.height * scale) {
        const auto convert = f.half_res ? debayer_rggb10_packed_half_to_yuy2_isp : debayer_rggb10_packed_to_yuy2_isp;
        if (convert(raw.bytes, raw.stride, raw.width, raw.height, yuy2, f.width * 2u,
                    f.r_gain_x256, f.b_gain_x256, f.brightness, stats)) return true;
    }
    if (!had_live) fill_yuy2_colorbars(yuy2, f.width, f.height, ++bars_num);
    return false;
}

}  // namespace pectin::cam::uvc
