#pragma once

#include "interfaces/mission_interfaces.h"
#include "providers/thread_safe_target_provider.h"
#include <memory>
#include <string>

enum class SolverType { ANALYTICAL, TABLE };
enum class ProviderType { JSON, UART };
enum class LoaderType { UART };

std::unique_ptr<IBallisticSolver> createSolver(SolverType type,
                                               const std::string& source = "");
std::unique_ptr<ThreadSafeTargetProvider> createProvider(ProviderType type,
                                                         const std::string& source = "");
std::unique_ptr<IConfigLoader> createLoader(LoaderType type);
