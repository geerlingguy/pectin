#pragma once
#include "kshim.h"
struct amdgpu_device;
static inline bool amdgpu_acpi_is_pcie_performance_request_supported(struct amdgpu_device *a) { return false; }
static inline int amdgpu_acpi_pcie_performance_request(struct amdgpu_device *a, unsigned char p, bool w) { return 0; }
