#pragma once

#include "mission_interfaces.hpp"

enum class SolverType { ANALYTICAL };
enum class ProviderType { JSON };
enum class LoaderType { FILE };

IBallisticSolver* createSolver(SolverType type);
ITargetProvider* createProvider(ProviderType type, const char* source);
IConfigLoader* createLoader(LoaderType type);
