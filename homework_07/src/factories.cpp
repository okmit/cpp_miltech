#include "factories.hpp"

#include "analytical_solver.hpp"
#include "file_config_loader.hpp"
#include "json_target_provider.hpp"

IBallisticSolver* createSolver(SolverType type)
{
    switch (type) {
        case SolverType::ANALYTICAL:
            return new AnalyticalSolver();
    }

    return nullptr;
}

ITargetProvider* createProvider(ProviderType type, const char* source)
{
    switch (type) {
        case ProviderType::JSON: {
            auto* provider = new JsonTargetProvider();
            if (!provider->load(source)) {
                delete provider;
                return nullptr;
            }
            return provider;
        }
    }

    return nullptr;
}

IConfigLoader* createLoader(LoaderType type)
{
    switch (type) {
        case LoaderType::FILE:
            return new FileConfigLoader();
    }

    return nullptr;
}
