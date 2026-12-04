#pragma once

#include <vamp/collision/environment.hh>
#include <vamp/collision/shapes.hh>
#include <vamp/planning/planners/aorrtc_settings.hh>
#include <vamp/planning/constraints/settings.hh>
#include <vamp/planning/planners/grrtstar_settings.hh>
#include <vamp/planning/planner.hh>
#include <vamp/planning/planners/rrtc_settings.hh>
#include <vamp/planning/planners/task_space_rrtc_settings.hh>
#include <vamp/planning/simplify_settings.hh>
#include <vamp/utils.hh>

#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace vamp::binding
{
    namespace nb_ = nanobind;
    namespace vp_ = vamp::planning;
    using namespace nb_::literals;

    // Every planner entry point is a single-goal/multi-goal overload pair on the same
    // name, sharing the leading arguments and docstring; the family-specific trailing
    // nanobind args (constraints etc.) select the overload family.
    template <typename Target, typename Single, typename Multi, typename... Extra>
    inline void register_planner_pair(
        Target &t,
        const char *name,
        const std::string &doc,
        Single single,
        Multi multi,
        const Extra &...extra)
    {
        t.def(
            name,
            single,
            "start"_a,
            "goal"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            extra...,
            doc.c_str());
        t.def(
            name,
            multi,
            "start"_a,
            "goal"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            extra...,
            doc.c_str());
    }

    template <typename Traits, vp_::Planner P, typename Settings, typename Target>
    inline void register_planner(Target &t, const char *name)
    {
        register_planner_pair(
            t,
            name,
            std::string("Plan using ") + name + ".",
            &Traits::template solve_single<P, Settings>,
            &Traits::template solve_multi<P, Settings>);
    }

    template <typename Traits, vp_::Planner P, typename Settings, typename Target>
    inline void register_constrained_planner(Target &t, const char *name)
    {
        register_planner_pair(
            t,
            name,
            std::string("Plan using ") + name +
                " subject to manifold constraints. Raises ValueError if the start or a goal "
                "violates the constraints; project them first.",
            &Traits::template solve_single_constrained<P, Settings>,
            &Traits::template solve_multi_constrained<P, Settings>,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{});
    }

    // Constraint-aware overloads on the same entry points as the unconstrained API: the
    // extra required `constraints` argument selects them. PRM and FCIT do not use the local
    // planner, so they have no constrained form.
    template <typename Traits, typename Target>
    inline void bind_constraint_methods(Target &t)
    {
        t.def(
            "project",
            &Traits::constraint_project,
            "configuration"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Project a configuration onto the constraint manifold. Raises ValueError if the "
            "projection does not converge.");

        t.def(
            "step",
            &Traits::constraint_step,
            "configuration"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "A single raw descent step toward the constraint manifold from a configuration, with "
            "no convergence check: returns the configuration after one step of the projection "
            "method.");
        t.def(
            "squared_error",
            &Traits::constraint_squared_error,
            "configuration"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Summed squared violation of the constraints at a configuration.");
        t.def(
            "satisfied",
            &Traits::constraint_satisfied,
            "configuration"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Whether a configuration satisfies every constraint within tolerance.");
        t.def(
            "simplify",
            &Traits::simplify_constrained,
            "path"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Simplification heuristics restricted to the constraint manifold. Raises ValueError "
            "if any path state violates the constraints.");
        t.def(
            "interpolate_path",
            &Traits::interpolate_constrained,
            "path"_a,
            "environment"_a,
            "n"_a,
            "constraints"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Interpolate a path to n states, project every state onto the constraint manifold and "
            "revalidate every edge (interpolate_and_project). solved is False, and the path the "
            "input unchanged, if a projection fails or an edge is in collision. Raises ValueError if "
            "any path state violates the constraints.");

        t.def(
            "task_space_rrtc",
            &Traits::solve_task_space,
            "start"_a,
            "goal_constraints"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            "constraint_settings"_a = vamp::planning::constraint::ConstraintSettings{},
            "Plan from a start configuration to a task-space goal region (the constraints, "
            "e.g. a TaskSpaceConstraint) without computing a goal configuration: RRT "
            "exploration plus goal-directed Levenberg-Marquardt walks toward the region.");

        register_constrained_planner<Traits, vp_::Planner::RRTC, vp_::RRTCSettings>(t, "rrtc");
        register_constrained_planner<Traits, vp_::Planner::AORRTC, vp_::AORRTCSettings>(t, "aorrtc");
        register_constrained_planner<Traits, vp_::Planner::GRRTSTAR, vp_::GRRTStarSettings>(t, "grrtstar");
    }

    template <typename Traits, typename Target>
    inline void bind_robot_methods(Target &t)
    {
        using Env = typename Traits::Env;
        const auto default_env = Env{};

        t.def(
            "fk",
            &Traits::fk,
            "configuration"_a,
            "Forward kinematics. Returns the robot's collision spheres in world frame.");
        t.def(
            "cuboid_fk",
            &Traits::cuboid_fk,
            "configuration"_a,
            "Forward kinematics of the robot's collision cuboids. Returns a list of Cuboids (empty if the robot "
            "has none).");
        t.def(
            "eefk",
            &Traits::eefk,
            "configuration"_a,
            "end_effector"_a = 0,
            "End-effector forward kinematics for the end-effector with the given index (see "
            "`end_effectors`). "
            "Returns a 4x4 transform.");
        t.def(
            "debug",
            &Traits::debug,
            "configuration"_a,
            "environment"_a = default_env,
            "Collision debug: which geometry (spheres, then cuboids) collides with each other and the environment.");
        t.def(
            "validate",
            &Traits::validate,
            "configuration"_a,
            "environment"_a = default_env,
            "check_bounds"_a = false,
            "Check whether a configuration is valid.");
        t.def(
            "validate_motion",
            &Traits::validate_motion,
            "configuration_in"_a,
            "configuration_out"_a,
            "environment"_a = default_env,
            "check_bounds"_a = true,
            "Check whether a straight-line motion between two configurations is valid.");
        t.def(
            "filter_self_from_pointcloud",
            &Traits::filter_self_from_pointcloud,
            "pc"_a,
            "point_radius"_a,
            "configuration"_a,
            "environment"_a = default_env,
            "Remove pointcloud points colliding with the robot (spheres and cuboids) or environment.");
        t.def(
            "simplify",
            &Traits::simplify,
            "path"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            "Simplification heuristics to post-process a path.");

        t.def("halton", &Traits::make_halton, "Create a Halton sampler for this robot.");
        t.def("xorshift", &Traits::make_xorshift, "Create an XORShift sampler.");
        t.def("phs_sampler", &Traits::make_phs_sampler, "phs"_a, "rng"_a, "Create a PHS sampler.");

        t.def(
            "roadmap",
            &Traits::roadmap,
            "start"_a,
            "goal"_a,
            "environment"_a,
            "settings"_a,
            "sampler"_a,
            "PRM roadmap construction.");

        register_planner<Traits, vp_::Planner::RRTC, vp_::RRTCSettings>(t, "rrtc");
        register_planner<Traits, vp_::Planner::PRM, typename Traits::PRMSettings>(t, "prm");
        register_planner<Traits, vp_::Planner::FCIT, typename Traits::FCITSettings>(t, "fcit");
        register_planner<Traits, vp_::Planner::AORRTC, vp_::AORRTCSettings>(t, "aorrtc");
        register_planner<Traits, vp_::Planner::GRRTSTAR, vp_::GRRTStarSettings>(t, "grrtstar");
    }

    template <typename Traits>
    inline auto bind_path_class(nb_::module_ &m, const char *name) -> nb_::class_<typename Traits::Path>
    {
        using P = typename Traits::Path;
        return nb_::class_<P>(m, name, "Path in configuration space represented as discrete waypoints.")
            .def(nb_::init<>(), "Default constructor, creates empty path.")
            .def("__len__", &P::size, "Return the number of waypoints in the path.")
            .def(
                "__getitem__",
                [](const P &p, std::size_t i)
                {
                    if (i >= p.size())
                    {
                        throw nb_::index_error();
                    }

                    return Traits::path_get(p, i);
                },
                "Get the i-th configuration in the path.")
            .def("cost", &P::cost, "Compute the total path length (by the l2-norm) of the path.")
            .def(
                "subdivide",
                &P::subdivide,
                "Subdivide the path by inserting a configuration at the midpoint of every segment.")
            .def(
                "interpolate_to_n_states",
                &P::interpolate_to_n_states,
                "n"_a,
                "Refine the path by interpolating to n states as evenly as possible.")
            .def(
                "interpolate_to_resolution",
                &P::interpolate_to_resolution,
                "resolution"_a,
                "Refine the path by interpolating segments up to the given resolution.")
            .def(
                "validate",
                [](P &p, const typename Traits::Env &e) { return Traits::path_validate(p, e); },
                "environment"_a,
                "Validate the path in an environment.")
            .def(
                "numpy",
                [](const P &p) { return Traits::path_numpy(p); },
                "Convert this path to an (n_waypoints, dimension) numpy array.");
    }

    template <typename Traits, typename Klass>
    inline void bind_path_io(Klass &k)
    {
        using P = typename Traits::Path;
        using C = typename Traits::Cfg;
        k.def(
             "__setitem__",
             [](P &p, std::size_t i, const C &c) { Traits::path_set(p, i, c); },
             "Set the i-th configuration of the path.")
            .def(
                "append",
                [](P &p, const C &c) { Traits::path_append(p, c); },
                "Append a configuration to the end of the path.")
            .def(
                "insert",
                [](P &p, std::size_t i, const C &c) { Traits::path_insert(p, i, c); },
                "Insert a configuration at index i.");
    }

    template <typename Traits>
    inline auto bind_planning_result(nb_::module_ &m, const char *name)
        -> nb_::class_<typename Traits::PlanningResult>
    {
        using R = typename Traits::PlanningResult;
        return nb_::class_<R>(m, name, "Result of a planning query.")
            .def(nb_::init<>(), "Empty constructor.")
            .def_prop_ro(
                "solved",
                [](const R &r) { return Traits::result_solved(r); },
                "Returns true if a solution was found.")
            .def_ro("path", &R::path, "The solution path, if found.")
            .def_ro("nanoseconds", &R::nanoseconds, "Nanoseconds taken to find the path.")
            .def_ro("iterations", &R::iterations, "Number of planner iterations used to find the path.")
            .def_ro(
                "size", &R::size, "Sizes of the planner's internal datastructures (e.g. tree node counts).");
    }

    template <typename Traits>
    inline auto bind_sampler(nb_::module_ &m, const char *name) -> nb_::class_<typename Traits::Sampler>
    {
        using S = typename Traits::Sampler;
        return nb_::class_<S>(m, name, "Sampler for robot configurations.")
            .def("reset", &S::reset, "Reset the sampler to its initial state.")
            .def(
                "skip",
                [](S &s, std::size_t n) { Traits::sampler_skip(s, n); },
                "n"_a,
                "Skip the next n samples.")
            .def("next", [](S &s) { return Traits::sampler_next(s); }, "Sample the next configuration.");
    }

    template <typename Traits>
    inline auto bind_phs_class(nb_::module_ &m, const char *name) -> nb_::class_<typename Traits::Phs>
    {
        using P = typename Traits::Phs;
        return nb_::class_<P>(m, name, "Prolate hyperspheroid for sampling.")
            .def(
                "set_transverse_diameter",
                [](P &p, float d) { Traits::phs_set_transverse_diameter(p, d); },
                "diameter"_a,
                "Set the PHS' transverse diameter.");
    }

    template <typename Traits, typename Klass>
    inline void bind_phs_io(Klass &k)
    {
        using P = typename Traits::Phs;
        using C = typename Traits::Cfg;
        k.def(
            "__init__",
            [](P *self, const C &focus_a, const C &focus_b)
            { Traits::phs_construct(self, focus_a, focus_b); },
            "focus_a"_a,
            "focus_b"_a,
            "Construct from two foci.");
        k.def(
            "transform",
            [](P &p, const C &x) { return Traits::phs_transform(p, x); },
            "x"_a,
            "Transform a unit-ball point into the PHS.");
    }

    template <typename Traits>
    inline auto bind_roadmap_class(nb_::module_ &m, const char *name) -> nb_::class_<typename Traits::Roadmap>
    {
        using R = typename Traits::Roadmap;
        return nb_::class_<R>(m, name, "Undirected graph in configuration space.")
            .def(nb_::init<>(), "Empty constructor.")
            .def(
                "__len__", [](const R &r) { return r.vertices.size(); }, "Return the number of vertices.")
            .def(
                "__getitem__",
                [](const R &r, std::size_t i)
                {
                    if (i >= r.vertices.size())
                    {
                        throw nb_::index_error();
                    }

                    return Traits::roadmap_vertex(r, i);
                },
                "Get the i-th vertex.")
            .def_ro("vertices", &R::vertices, "List of all vertices (configurations) in the roadmap.")
            .def_ro("edges", &R::edges, "List of all undirected edge pairs, by vertex index.")
            .def_ro("nanoseconds", &R::nanoseconds, "Nanoseconds taken to construct roadmap.")
            .def_ro("iterations", &R::iterations, "Number of iterations taken to construct roadmap.");
    }
}  // namespace vamp::binding
