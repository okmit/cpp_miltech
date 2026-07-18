#pragma once

#include "interfaces/mission_interfaces.h"
#include <memory>
#include <string>

enum class SolverType { ANALYTICAL, TABLE };
enum class ProviderType { JSON };
enum class LoaderType { FILE };

std::unique_ptr<IBallisticSolver> createSolver(SolverType type,
                                               const std::string& source = "");
std::unique_ptr<ITargetProvider> createProvider(ProviderType type, const std::string& source);
std::unique_ptr<IConfigLoader> createLoader(LoaderType type);
