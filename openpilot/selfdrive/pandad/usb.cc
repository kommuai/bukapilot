#include "selfdrive/pandad/panda_comms.h"

#include <memory>
#include <stdexcept>

#include "common/swaglog.h"

namespace {

constexpr uint16_t PANDA_USB_VID = 0x3801;
constexpr uint16_t PANDA_USB_PID = 0xddcc;

libusb_context *init_usb_ctx() {
  libusb_context *context = nullptr;
  int err = libusb_init(&context);
  if (err != 0) {
    LOGE("libusb initialization error: %s", libusb_strerror(static_cast<libusb_error>(err)));
    return nullptr;
  }

#if LIBUSB_API_VERSION >= 0x01000106
  libusb_set_option(context, LIBUSB_OPTION_LOG_LEVEL, LIBUSB_LOG_LEVEL_INFO);
#else
  libusb_set_debug(context, 3);
#endif
  return context;
}

}  // namespace

PandaUsbHandle::PandaUsbHandle(std::string serial) {
  ssize_t num_devices;
  libusb_device **dev_list = nullptr;
  int err = 0;

  ctx = init_usb_ctx();
  if (!ctx) {
    throw std::runtime_error("Error connecting to panda: libusb initialization failed");
  }

  num_devices = libusb_get_device_list(ctx, &dev_list);
  if (num_devices < 0) {
    goto fail;
  }

  for (ssize_t i = 0; i < num_devices; ++i) {
    libusb_device_descriptor desc = {};
    if (libusb_get_device_descriptor(dev_list[i], &desc) != 0 ||
        desc.idVendor != PANDA_USB_VID || desc.idProduct != PANDA_USB_PID) {
      continue;
    }

    libusb_device_handle *candidate = nullptr;
    if (libusb_open(dev_list[i], &candidate) != 0 || candidate == nullptr) {
      continue;
    }

    unsigned char desc_serial[26] = {};
    int ret = libusb_get_string_descriptor_ascii(candidate, desc.iSerialNumber, desc_serial, sizeof(desc_serial));
    if (ret < 0) {
      libusb_close(candidate);
      continue;
    }

    std::string candidate_serial(reinterpret_cast<char *>(desc_serial), ret);
    if (serial.empty() || serial == candidate_serial) {
      hw_serial = std::move(candidate_serial);
      dev_handle = candidate;
      break;
    }
    libusb_close(candidate);
  }

  if (dev_handle == nullptr) {
    goto fail;
  }

  libusb_free_device_list(dev_list, 1);
  dev_list = nullptr;

  if (libusb_kernel_driver_active(dev_handle, 0) == 1) {
    libusb_detach_kernel_driver(dev_handle, 0);
  }

  err = libusb_set_configuration(dev_handle, 1);
  if (err != 0) {
    goto fail;
  }

  err = libusb_claim_interface(dev_handle, 0);
  if (err != 0) {
    goto fail;
  }

  return;

fail:
  if (dev_list != nullptr) {
    libusb_free_device_list(dev_list, 1);
  }
  cleanup();
  throw std::runtime_error("Error connecting to panda over USB");
}

PandaUsbHandle::~PandaUsbHandle() {
  std::lock_guard lk(hw_lock);
  connected = false;
  cleanup();
}

void PandaUsbHandle::cleanup() {
  if (dev_handle != nullptr) {
    libusb_release_interface(dev_handle, 0);
    libusb_close(dev_handle);
    dev_handle = nullptr;
  }

  if (ctx != nullptr) {
    libusb_exit(ctx);
    ctx = nullptr;
  }
}

std::vector<std::string> PandaUsbHandle::list() {
  static std::unique_ptr<libusb_context, decltype(&libusb_exit)> context(init_usb_ctx(), libusb_exit);
  std::vector<std::string> serials;
  if (!context) {
    return serials;
  }

  libusb_device **dev_list = nullptr;
  ssize_t num_devices = libusb_get_device_list(context.get(), &dev_list);
  if (num_devices < 0) {
    LOGE("libusb can't get device list");
    return serials;
  }

  for (ssize_t i = 0; i < num_devices; ++i) {
    libusb_device_descriptor desc = {};
    if (libusb_get_device_descriptor(dev_list[i], &desc) != 0 ||
        desc.idVendor != PANDA_USB_VID || desc.idProduct != PANDA_USB_PID) {
      continue;
    }

    libusb_device_handle *handle = nullptr;
    if (libusb_open(dev_list[i], &handle) != 0 || handle == nullptr) {
      continue;
    }

    unsigned char desc_serial[26] = {};
    int ret = libusb_get_string_descriptor_ascii(handle, desc.iSerialNumber, desc_serial, sizeof(desc_serial));
    libusb_close(handle);
    if (ret > 0) {
      serials.emplace_back(reinterpret_cast<char *>(desc_serial), ret);
    }
  }

  libusb_free_device_list(dev_list, 1);
  return serials;
}

void PandaUsbHandle::handle_usb_issue(int err, const char func[]) {
  LOGE_100("usb error %d \"%s\" in %s", err, libusb_strerror(static_cast<libusb_error>(err)), func);
  if (err == LIBUSB_ERROR_NO_DEVICE) {
    LOGE("lost connection");
    connected = false;
  }
}

int PandaUsbHandle::control_write(uint8_t request, uint16_t param1, uint16_t param2, unsigned int timeout) {
  const uint8_t request_type = LIBUSB_ENDPOINT_OUT | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE;
  if (!connected) {
    return LIBUSB_ERROR_NO_DEVICE;
  }

  std::lock_guard lk(hw_lock);
  int err;
  do {
    err = libusb_control_transfer(dev_handle, request_type, request, param1, param2, nullptr, 0, timeout);
    if (err < 0) {
      handle_usb_issue(err, __func__);
    }
  } while (err < 0 && connected);
  return err;
}

int PandaUsbHandle::control_read(uint8_t request, uint16_t param1, uint16_t param2, unsigned char *data,
                                 uint16_t length, unsigned int timeout) {
  const uint8_t request_type = LIBUSB_ENDPOINT_IN | LIBUSB_REQUEST_TYPE_VENDOR | LIBUSB_RECIPIENT_DEVICE;
  if (!connected) {
    return LIBUSB_ERROR_NO_DEVICE;
  }

  std::lock_guard lk(hw_lock);
  int err;
  do {
    err = libusb_control_transfer(dev_handle, request_type, request, param1, param2, data, length, timeout);
    if (err < 0) {
      handle_usb_issue(err, __func__);
    }
  } while (err < 0 && connected);
  return err;
}

int PandaUsbHandle::bulk_write(unsigned char endpoint, unsigned char *data, int length, unsigned int timeout) {
  if (!connected) {
    return 0;
  }

  std::lock_guard lk(hw_lock);
  int err;
  int transferred = 0;
  do {
    err = libusb_bulk_transfer(dev_handle, endpoint, data, length, &transferred, timeout);
    if (err == LIBUSB_ERROR_TIMEOUT) {
      LOGW("Transmit buffer full");
      break;
    } else if (err != 0) {
      handle_usb_issue(err, __func__);
    } else if (length != transferred) {
      comms_healthy = false;
      LOGE_100("short USB write: sent %d of %d bytes", transferred, length);
      break;
    }
  } while (err != 0 && connected);
  return transferred;
}

int PandaUsbHandle::bulk_read(unsigned char endpoint, unsigned char *data, int length, unsigned int timeout) {
  if (!connected) {
    return 0;
  }

  std::lock_guard lk(hw_lock);
  int err;
  int transferred = 0;
  do {
    err = libusb_bulk_transfer(dev_handle, endpoint, data, length, &transferred, timeout);
    if (err == LIBUSB_ERROR_TIMEOUT) {
      break;
    } else if (err == LIBUSB_ERROR_OVERFLOW) {
      comms_healthy = false;
      LOGE_100("USB overflow got 0x%x", transferred);
    } else if (err != 0) {
      handle_usb_issue(err, __func__);
    }
  } while (err != 0 && connected);
  return transferred;
}
