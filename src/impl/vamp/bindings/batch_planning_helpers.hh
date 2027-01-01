#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include <vamp/planning/validate.hh>
#include <vamp/random/halton.hh>

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

namespace vamp::binding
{
    static constexpr const std::size_t batch_helper_rake = vamp::FloatVectorWidth;

    // Default number of motions an OpenMP thread claims at a time. Affects load balancing only, not results.
    static constexpr const int motion_chunk_size = 64;

    inline void require_valid_chunk_size(int chunk_size)
    {
        if (chunk_size < 1)
        {
            throw std::runtime_error("chunk_size must be at least 1");
        }
    }

    // Either one environment for every row of a batch, or a list with one environment per row.
    template <typename Environment>
    using EnvironmentArgument = std::variant<const Environment *, std::vector<const Environment *>>;

    template <typename Environment>
    inline auto environment_per_row(
        const EnvironmentArgument<Environment> &argument,
        std::size_t n,
        const std::string &name) -> std::vector<const Environment *>
    {
        auto environments = std::holds_alternative<const Environment *>(argument) ?
                                std::vector<const Environment *>(n, std::get<0>(argument)) :
                                std::get<1>(argument);
        if (environments.size() != n)
        {
            throw std::runtime_error(name + " expects one environment, or one per row");
        }

        if (std::find(environments.begin(), environments.end(), nullptr) != environments.end())
        {
            throw std::runtime_error(name + " does not accept None as an environment");
        }

        return environments;
    }

    // Build a configuration from `Robot::dimension` scalars read through `at(d)`.
    // Goes through a padded, aligned buffer so we never read past the end of a
    // tightly-packed numpy row, and works for any stride.
    template <typename Robot, typename Configuration, typename AccessorT>
    inline auto load_configuration(const AccessorT &at) noexcept -> Configuration
    {
        std::array<float, Robot::dimension> buffer;
        for (std::size_t d = 0; d < Robot::dimension; ++d)
        {
            buffer[d] = at(d);
        }

        return Configuration(buffer);
    }

    template <typename Robot, typename Configuration>
    inline auto in_bounds(Configuration configuration) noexcept -> bool
    {
        Robot::descale_configuration(configuration);
        return (configuration <= 1.F).all() and (configuration >= 0.F).all();
    }

    // Bind a batched version of any planner that has a `PlannerHelper::single`. Settings is deduced from
    // `plan`.
    template <typename Robot, typename HelperT, typename Settings>
    inline void bind_planner_batch(
        nanobind::module_ &submodule,
        const char *name,
        const char *description,
        typename HelperT::PlanningResult (*plan)(
            const typename HelperT::Type &,
            const typename HelperT::Type &,
            const typename HelperT::EnvironmentInput &,
            const Settings &,
            typename HelperT::RNG::Ptr))
    {
        namespace nb = nanobind;
        using namespace nb::literals;

        using RowArray = nb::ndarray<const float, nb::shape<-1, Robot::dimension>, nb::device::cpu>;

        submodule.def(
            name,
            [name = std::string(name), plan](
                const RowArray &start,
                const RowArray &goal,
                const EnvironmentArgument<typename HelperT::EnvironmentInput> &environment,
                const Settings &settings) -> std::vector<typename HelperT::PlanningResult>
            {
                const std::size_t n = start.shape(0);
                if (goal.shape(0) != n)
                {
                    throw std::runtime_error(name + " expects same number of rows in start and goal");
                }

                const auto environments = environment_per_row(environment, n, name);
                std::vector<typename HelperT::PlanningResult> results(n);
                const auto start_view = start.view();
                const auto goal_view = goal.view();

#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 1)
#endif
                for (std::size_t i = 0; i < n; ++i)
                {
                    typename HelperT::Type config_start{};
                    typename HelperT::Type config_goal{};
                    for (std::size_t d = 0; d < Robot::dimension; ++d)
                    {
                        config_start[d] = start_view(i, d);
                        config_goal[d] = goal_view(i, d);
                    }

                    // `plan` makes its own copy of the environment. Attachments hold mutable state, so
                    // threads must not share one.
                    auto rng = std::make_shared<vamp::rng::Halton<Robot>>();
                    results[i] = plan(config_start, config_goal, *environments[i], settings, rng);
                }

                return results;
            },
            "start"_a,
            "goal"_a,
            "environment"_a,
            "settings"_a,
            description);
    }

    template <typename Robot, typename HelperT>
    inline void bind_batch_planning_helpers(nanobind::module_ &submodule)
    {
        namespace nb = nanobind;
        using namespace nb::literals;

        using Configuration = typename HelperT::Configuration;
        using EnvironmentVector = typename HelperT::EnvironmentVector;
        using RowArray = nb::ndarray<const float, nb::shape<-1, Robot::dimension>, nb::device::cpu>;

        static constexpr auto validate = vamp::planning::validate_motion<Robot, batch_helper_rake, 1>;

        submodule.def(
            "validate_motion_batch",
            [](const RowArray &a,
               const RowArray &b,
               const EnvironmentArgument<typename HelperT::EnvironmentInput> &environment,
               bool check_bounds,
               int chunk_size) -> nb::ndarray<nb::numpy, bool, nb::shape<-1>, nb::device::cpu>
            {
                require_valid_chunk_size(chunk_size);

                const std::size_t n = a.shape(0);
                if (b.shape(0) != n)
                {
                    throw std::runtime_error("validate_motion_batch expects same number of rows in a and b");
                }

                const auto environments = environment_per_row(environment, n, "validate_motion_batch");

                auto *results_data = new bool[n];
                nb::capsule owner(
                    results_data, [](void *p) noexcept { delete[] reinterpret_cast<bool *>(p); });

                const auto a_view = a.view();
                const auto b_view = b.view();

#ifdef _OPENMP
#pragma omp parallel
#endif
                {
                    // Attachments hold mutable state, so threads must not share a converted environment.
                    std::unordered_map<const typename HelperT::EnvironmentInput *, EnvironmentVector>
                        converted;

#ifdef _OPENMP
#pragma omp for schedule(dynamic, chunk_size)
#endif
                    for (std::size_t i = 0; i < n; ++i)
                    {
                        const auto config_a = load_configuration<Robot, Configuration>(
                            [&](std::size_t d) { return a_view(i, d); });
                        const auto config_b = load_configuration<Robot, Configuration>(
                            [&](std::size_t d) { return b_view(i, d); });

                        const auto &env =
                            converted.try_emplace(environments[i], *environments[i]).first->second;

                        results_data[i] = (not check_bounds or
                                           (in_bounds<Robot>(config_a) and in_bounds<Robot>(config_b))) and
                                          validate(config_a, config_b, env);
                    }
                }

                return nb::ndarray<nb::numpy, bool, nb::shape<-1>, nb::device::cpu>(results_data, {n}, owner);
            },
            "a"_a,
            "b"_a,
            "environment"_a = vamp::collision::Environment<float>(),
            "check_bounds"_a = true,
            "chunk_size"_a = motion_chunk_size,
            "Validate a batch of motions a[i] -> b[i] and return boolean results. Matches validate_motion, "
            "including its check_bounds default. environment is one environment, or a list with one per "
            "motion. chunk_size is the number of motions a thread claims at a time; it affects speed only.");
    }
}  // namespace vamp::binding
