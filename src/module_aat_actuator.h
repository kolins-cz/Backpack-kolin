#pragma once

#include "module_aat_motion.h"

#include <stdint.h>

namespace AatActuator
{
void Init();
void Tick(uint32_t now);
// Returns false when the target was refused
bool Update(const AatMechanicalTarget &target, uint32_t now);
void StopMotion();
bool IsReady();
bool SupportsMode(AatMechanicalMode mode);
void GetEstimatedTarget(AatMechanicalTarget &target);
const char *Type();
}
