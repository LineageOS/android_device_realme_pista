/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "CameraOemlayerWrapper"

#include <dlfcn.h>
#include <errno.h>
#include <hardware/camera3.h>
#include <hardware/camera_common.h>
#include <hardware/hardware.h>
#include <log/log.h>
#include <string.h>
#include <system/camera_metadata.h>

#include <mutex>
#include <unordered_map>
#include <vector>

namespace {

// Size of the proprietary Oplus extended camera_module_t HMI symbol in
// /odm/lib64/hw/camera.oemlayer.so (includes OEM extension callbacks past
// camera_module_t).
constexpr size_t kOemCameraModuleSize = 400;

// GRALLOC_USAGE_HW_CAMERA_ZSL = GRALLOC_USAGE_HW_CAMERA_WRITE | GRALLOC_USAGE_HW_CAMERA_READ.
constexpr uint32_t kGrallocUsageHwCameraZsl = 0x00060000;

struct alignas(void*) ExtendedCameraModule {
    union {
        camera_module_t base;
        uint8_t raw[512];
    };
};

static_assert(sizeof(ExtendedCameraModule) >= kOemCameraModuleSize,
              "ExtendedCameraModule buffer too small for OEM camera module");

std::once_flag g_init_once;
bool g_init_ok = false;
void* g_real_handle = nullptr;
camera_module_t* g_real_module = nullptr;

int (*g_real_open)(const struct hw_module_t* module, const char* id,
                   struct hw_device_t** device) = nullptr;
int (*g_real_get_camera_info)(int camera_id, struct camera_info* info) = nullptr;

std::mutex g_lock;
std::unordered_map<int, camera_metadata_t*> g_modified_metadata;
std::unordered_map<camera3_device_t*, camera3_device_ops_t*> g_device_ops_map;
std::unordered_map<camera3_device_t*, int (*)(struct hw_device_t*)> g_device_close_map;

int configure_streams_wrapper(const struct camera3_device* dev,
                              camera3_stream_configuration_t* stream_list);
int device_close_wrapper(struct hw_device_t* device);
int open_wrapper(const struct hw_module_t* module, const char* id,
                 struct hw_device_t** device);
int get_camera_info_wrapper(int camera_id, struct camera_info* info);

hw_module_methods_t g_methods_wrapper = {
    .open = open_wrapper,
};

}  // namespace

extern "C" {
ExtendedCameraModule HAL_MODULE_INFO_SYM = {
    .base = {
        .common = {
            .tag = HARDWARE_MODULE_TAG,
            .module_api_version = CAMERA_MODULE_API_VERSION_2_5,
            .hal_api_version = HARDWARE_HAL_API_VERSION,
            .id = CAMERA_HARDWARE_MODULE_ID,
            .name = "Oplus Camera HAL Wrapper",
            .author = "LineageOS",
            .methods = &g_methods_wrapper,
            .dso = nullptr,
            .reserved = {0},
        },
        .get_number_of_cameras = nullptr,
        .get_camera_info = get_camera_info_wrapper,
        .set_callbacks = nullptr,
        .get_vendor_tag_ops = nullptr,
        .open_legacy = nullptr,
        .set_torch_mode = nullptr,
        .init = nullptr,
        .get_physical_camera_info = nullptr,
        .is_stream_combination_supported = nullptr,
        .notify_device_state_change = nullptr,
        .reserved = {nullptr, nullptr},
    },
};
}

namespace {

bool ensure_real_module() {
    std::call_once(g_init_once, []() {
        const char* paths[] = {
            "/odm/lib64/hw/camera.oemlayer.so",
            "/vendor/lib64/hw/camera.oemlayer.so",
        };
        for (const char* path : paths) {
            void* handle = dlopen(path, RTLD_NOW);
            if (handle == nullptr) {
                const char* err = dlerror();
                ALOGW("%s: dlopen(%s) failed: %s", __FUNCTION__, path,
                      err != nullptr ? err : "unknown");
                continue;
            }
            auto* mod = reinterpret_cast<camera_module_t*>(
                dlsym(handle, HAL_MODULE_INFO_SYM_AS_STR));
            if (mod == nullptr) {
                dlclose(handle);
                continue;
            }

            g_real_handle = handle;
            g_real_module = mod;

            // Preserve all standard and proprietary Oplus extension method
            // pointers from the real OEM module.
            memcpy(&HAL_MODULE_INFO_SYM, g_real_module, kOemCameraModuleSize);

            if (g_real_module->common.methods != nullptr) {
                g_real_open = g_real_module->common.methods->open;
            }
            g_real_get_camera_info = g_real_module->get_camera_info;

            g_methods_wrapper.open = open_wrapper;
            HAL_MODULE_INFO_SYM.base.common.methods = &g_methods_wrapper;
            HAL_MODULE_INFO_SYM.base.get_camera_info = get_camera_info_wrapper;

            ALOGI("%s: Loaded real camera module from %s", __FUNCTION__, path);
            g_init_ok = true;
            return;
        }
        ALOGE("%s: Failed to load camera.oemlayer.so", __FUNCTION__);
    });
    return g_init_ok;
}

__attribute__((constructor)) void constructor_wrapper() {
    ensure_real_module();
}

void strip_input_stream_configs(camera_metadata_t* metadata, uint32_t tag,
                                int32_t output_enum, int camera_id) {
    camera_metadata_entry_t entry;
    if (find_camera_metadata_entry(metadata, tag, &entry) != 0) {
        return;
    }

    std::vector<int32_t> filtered;
    filtered.reserve(entry.count);
    size_t stripped = 0;
    for (size_t i = 0; i + 3 < entry.count; i += 4) {
        int32_t is_input = entry.data.i32[i + 3];
        if (is_input == output_enum) {
            filtered.push_back(entry.data.i32[i]);
            filtered.push_back(entry.data.i32[i + 1]);
            filtered.push_back(entry.data.i32[i + 2]);
            filtered.push_back(is_input);
        } else {
            stripped++;
        }
    }

    if (stripped > 0) {
        update_camera_metadata_entry(metadata, entry.index, filtered.data(),
                                     filtered.size(), nullptr);
        ALOGI("%s: Stripped %zu input stream configs from tag 0x%x for camera %d",
              __FUNCTION__, stripped, tag, camera_id);
    }
}

camera_metadata_t* sanitize_static_metadata(const camera_metadata_t* src,
                                            int camera_id) {
    size_t entry_capacity = get_camera_metadata_entry_count(src) + 16;
    size_t data_capacity = get_camera_metadata_data_count(src) + 256;
    camera_metadata_t* copy = allocate_camera_metadata(entry_capacity, data_capacity);
    if (copy == nullptr) {
        return nullptr;
    }
    if (append_camera_metadata(copy, src) != 0) {
        free_camera_metadata(copy);
        return nullptr;
    }

    // Remove reprocessing capabilities so clients (e.g. CameraX ZslControlImpl)
    // do not configure ZSL input/output streams that trigger ChiX
    // ZSLSnapshotYUVHAL:
    //  1. On logical SAT camera 0, ZSLSnapshotYUVHAL deadlocks lens switching on zoom.
    //  2. With Ultra HDR (JpegRCompositeStream), ZSLSnapshotYUVHAL +
    //     InternalZSLYuv2Jpeg fails to populate the internal P010 stream, hanging
    //     capture on both logical and physical cameras.
    // Ultra HDR (JPEG_R) tags are intentionally left untouched so Ultra HDR
    // continues to work on all cameras including logical camera 0.
    camera_metadata_entry_t cap_entry;
    if (find_camera_metadata_entry(copy, ANDROID_REQUEST_AVAILABLE_CAPABILITIES,
                                   &cap_entry) == 0) {
        std::vector<uint8_t> new_caps;
        new_caps.reserve(cap_entry.count);
        for (size_t i = 0; i < cap_entry.count; i++) {
            uint8_t cap = cap_entry.data.u8[i];
            if (cap == ANDROID_REQUEST_AVAILABLE_CAPABILITIES_PRIVATE_REPROCESSING ||
                cap == ANDROID_REQUEST_AVAILABLE_CAPABILITIES_YUV_REPROCESSING ||
                cap == ANDROID_REQUEST_AVAILABLE_CAPABILITIES_REMOSAIC_REPROCESSING) {
                ALOGI("%s: Stripping reprocessing capability %u for camera %d",
                      __FUNCTION__, cap, camera_id);
                continue;
            }
            new_caps.push_back(cap);
        }
        update_camera_metadata_entry(copy, cap_entry.index, new_caps.data(),
                                     new_caps.size(), nullptr);
    }

    // Set REQUEST_MAX_NUM_INPUT_STREAMS to 0.
    int32_t max_input_streams = 0;
    camera_metadata_entry_t input_entry;
    if (find_camera_metadata_entry(copy, ANDROID_REQUEST_MAX_NUM_INPUT_STREAMS,
                                   &input_entry) == 0) {
        update_camera_metadata_entry(copy, input_entry.index, &max_input_streams, 1,
                                     nullptr);
    } else {
        add_camera_metadata_entry(copy, ANDROID_REQUEST_MAX_NUM_INPUT_STREAMS,
                                  &max_input_streams, 1);
    }

    // Strip INPUT entries from SCALER_AVAILABLE_STREAM_CONFIGURATIONS(_MAXIMUM_RESOLUTION).
    strip_input_stream_configs(
        copy, ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS,
        ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT, camera_id);
    strip_input_stream_configs(
        copy, ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_MAXIMUM_RESOLUTION,
        ANDROID_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_MAXIMUM_RESOLUTION_OUTPUT,
        camera_id);

    // Delete reprocessing-only tags for metadata consistency when max input streams == 0.
    const uint32_t tags_to_delete[] = {
        ANDROID_SCALER_AVAILABLE_INPUT_OUTPUT_FORMATS_MAP,
        ANDROID_SCALER_AVAILABLE_INPUT_OUTPUT_FORMATS_MAP_MAXIMUM_RESOLUTION,
        ANDROID_REPROCESS_MAX_CAPTURE_STALL,
    };
    for (uint32_t tag : tags_to_delete) {
        camera_metadata_entry_t entry;
        if (find_camera_metadata_entry(copy, tag, &entry) == 0) {
            delete_camera_metadata_entry(copy, entry.index);
        }
    }

    sort_camera_metadata(copy);
    return copy;
}

int get_camera_info_wrapper(int camera_id, struct camera_info* info) {
    if (!ensure_real_module() || g_real_get_camera_info == nullptr) {
        return -ENODEV;
    }

    int ret = g_real_get_camera_info(camera_id, info);
    if (ret != 0 || info == nullptr || info->static_camera_characteristics == nullptr) {
        return ret;
    }

    std::lock_guard<std::mutex> lock(g_lock);
    auto it = g_modified_metadata.find(camera_id);
    if (it != g_modified_metadata.end()) {
        info->static_camera_characteristics = it->second;
        return 0;
    }

    camera_metadata_t* sanitized =
        sanitize_static_metadata(info->static_camera_characteristics, camera_id);
    if (sanitized != nullptr) {
        g_modified_metadata[camera_id] = sanitized;
        info->static_camera_characteristics = sanitized;
    }

    return 0;
}

int configure_streams_wrapper(const struct camera3_device* dev,
                              camera3_stream_configuration_t* stream_list) {
    if (dev == nullptr || stream_list == nullptr) {
        return -EINVAL;
    }

    camera3_device_ops_t* orig_ops = nullptr;
    {
        std::lock_guard<std::mutex> lock(g_lock);
        auto it = g_device_ops_map.find(const_cast<camera3_device_t*>(dev));
        if (it != g_device_ops_map.end()) {
            orig_ops = it->second;
        }
    }

    if (orig_ops == nullptr || orig_ops->configure_streams == nullptr) {
        return -EINVAL;
    }

    // Guard against cameraserver's Camera3OutputStream::applyZSLUsageQuirk()
    // tagging opaque ImageReader streams with GRALLOC_USAGE_HW_CAMERA_ZSL
    // (0x60000), which causes ChiX UsecaseSelector::IsZSLOutStream() to
    // instantiate ZSLSnapshotYUVHAL even without an input stream.
    for (size_t i = 0; i < stream_list->num_streams; i++) {
        camera3_stream_t* s = stream_list->streams[i];
        if (s == nullptr) {
            continue;
        }
        if (s->stream_type == CAMERA3_STREAM_INPUT) {
            ALOGW("%s: Rejecting unsupported CAMERA3_STREAM_INPUT stream %zu (%ux%u, format 0x%x)",
                  __FUNCTION__, i, s->width, s->height, s->format);
            return -EINVAL;
        }
        if (s->stream_type == CAMERA3_STREAM_OUTPUT &&
            (s->usage & kGrallocUsageHwCameraZsl) == kGrallocUsageHwCameraZsl) {
            ALOGI("%s: Stripping GRALLOC_USAGE_HW_CAMERA_ZSL from stream %zu (%ux%u, format 0x%x)",
                  __FUNCTION__, i, s->width, s->height, s->format);
            s->usage &= ~kGrallocUsageHwCameraZsl;
        }
    }

    return orig_ops->configure_streams(dev, stream_list);
}

int device_close_wrapper(struct hw_device_t* device) {
    if (device == nullptr) {
        return 0;
    }

    auto* cam3_dev = reinterpret_cast<camera3_device_t*>(device);
    camera3_device_ops_t* orig_ops = nullptr;
    int (*orig_close)(struct hw_device_t*) = nullptr;
    camera3_device_ops_t* ops_wrapper = nullptr;

    {
        std::lock_guard<std::mutex> lock(g_lock);
        auto it_ops = g_device_ops_map.find(cam3_dev);
        if (it_ops != g_device_ops_map.end()) {
            orig_ops = it_ops->second;
            ops_wrapper = cam3_dev->ops;
            g_device_ops_map.erase(it_ops);
        }
        auto it_close = g_device_close_map.find(cam3_dev);
        if (it_close != g_device_close_map.end()) {
            orig_close = it_close->second;
            g_device_close_map.erase(it_close);
        }
    }

    if (orig_ops != nullptr) {
        cam3_dev->ops = orig_ops;
    }
    if (orig_close != nullptr) {
        cam3_dev->common.close = orig_close;
    }
    delete ops_wrapper;

    if (orig_close != nullptr) {
        return orig_close(device);
    }
    return 0;
}

int open_wrapper(const struct hw_module_t* /*module*/, const char* id,
                 struct hw_device_t** device) {
    if (!ensure_real_module() || g_real_open == nullptr) {
        return -ENODEV;
    }

    int ret = g_real_open(reinterpret_cast<const hw_module_t*>(g_real_module), id,
                          device);
    if (ret != 0 || device == nullptr || *device == nullptr) {
        return ret;
    }

    auto* cam3_dev = reinterpret_cast<camera3_device_t*>(*device);
    if (cam3_dev->ops != nullptr) {
        std::lock_guard<std::mutex> lock(g_lock);
        auto* new_ops = new camera3_device_ops_t(*cam3_dev->ops);
        g_device_ops_map[cam3_dev] = cam3_dev->ops;
        g_device_close_map[cam3_dev] = cam3_dev->common.close;

        new_ops->configure_streams = configure_streams_wrapper;
        cam3_dev->ops = new_ops;
        cam3_dev->common.close = device_close_wrapper;
    }

    return 0;
}

}  // namespace
