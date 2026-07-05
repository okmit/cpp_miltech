#include "config/factories.h"

#include "config/file_config_loader.h"
#include "providers/json_target_provider.h"
#include "solvers/analytical_solver.h"

IBallisticSolver* createSolver(SolverType type)
{
    switch (type) {
        case SolverType::ANALYTICAL:
            return new AnalyticalSolver();
    }

    return nullptr;
}

ITargetProvider* createProvider(ProviderType type, const std::string& source)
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
