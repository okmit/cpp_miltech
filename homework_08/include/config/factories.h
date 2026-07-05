#pragma once

#include "interfaces/mission_interfaces.h"
#include <string>

enum class SolverType { ANALYTICAL };
enum class ProviderType { JSON };
enum class LoaderType { FILE };

IBallisticSolver* createSolver(SolverType type);
ITargetProvider* createProvider(ProviderType type, const std::string& source);
IConfigLoader* createLoader(LoaderType type);
