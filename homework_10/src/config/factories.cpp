#include "config/factories.h"

#include "config/file_config_loader.h"
#include "providers/thread_safe_target_provider.h"
#include "solvers/analytical_solver.h"
#include "solvers/table_solver.h"

std::unique_ptr<IBallisticSolver> createSolver(SolverType type, const std::string& source)
{
    switch (type) {
        case SolverType::ANALYTICAL:
            return std::make_unique<AnalyticalSolver>();
        case SolverType::TABLE: {
            auto solver = std::make_unique<TableSolver>();
            if (!solver->load(source)) {
                return nullptr;
            }
            return solver;
        }
    }

    return nullptr;
}

std::unique_ptr<ThreadSafeTargetProvider> createProvider(ProviderType type,
                                                         const std::string& source)
{
    switch (type) {
        case ProviderType::JSON: {
            auto provider = std::make_unique<ThreadSafeTargetProvider>();
            if (!provider->load(source)) {
                return nullptr;
            }
            return provider;
        }
    }

    return nullptr;
}

std::unique_ptr<IConfigLoader> createLoader(LoaderType type)
{
    switch (type) {
        case LoaderType::FILE:
            return std::make_unique<FileConfigLoader>();
    }

    return nullptr;
}
