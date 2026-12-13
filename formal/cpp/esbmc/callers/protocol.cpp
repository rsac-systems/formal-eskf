// SPDX-License-Identifier: BSD-3-Clause

// Execute the complete current Run/process_imu/advance_fusion definitions.
// Session effects are contract summaries; payload tokens preserve identity,
// not numerical contents. Input decoding/publication have separate obligations.
#include <cstdint>
#include <optional>
#include "../../../../apps/px4/module/DeploymentProfile.hpp"
#include "optional.hpp"

extern bool nondet_bool();
extern unsigned nondet_unsigned();
extern std::uint64_t nondet_time();
extern void __ESBMC_assume(bool);
extern void __ESBMC_assert(bool, char const *);

namespace
{
namespace profile = formal_eskf::px4::profile;

struct Trace
{
    unsigned process{}, healthy{}, attitude{}, innovations{}, reports{}, ground{}, gnss{}, magnetic{}, barometer{};
    unsigned begin{}, provider{}, complete{}, navigation{}, changes{}, status{}, bias{}, diagnostics{};
    unsigned stage{};
    std::uint64_t process_time{}, callback_time{}, status_time{}, diagnostic_time{};
    bool post_process_fault{}, post_process_initialized{}, post_begin_fault{};
} trace;

std::uint64_t clock_time;

std::uint64_t hrt_absolute_time()
{
    auto const next = nondet_time();
    __ESBMC_assume(next >= clock_time); // External monotonic clock.
    clock_time = next;
    return next;
}

unsigned perf_balance[3];

void perf_begin(unsigned id)
{
    __ESBMC_assert(id < 3 && perf_balance[id] == 0, "Performance scopes do not overlap themselves");
    ++perf_balance[id];
}

void perf_end(unsigned id)
{
    __ESBMC_assert(id < 3 && perf_balance[id] == 1, "Performance scopes close exactly once");
    --perf_balance[id];
}

struct Input
{
    unsigned identity{};

    unsigned mean_rates() const { return identity; }
};

struct Context
{
    unsigned land, vehicle;
};

struct Model
{
    using sample_type = unsigned;
};

struct Request
{
    bool required{};
    unsigned identity{};
};

struct Session
{
    bool initialized_value{}, fault_value{}, ready_value{}, healthy_value{};
    bool process_fault{}, process_initializes{}, begin_fault{}, completion{};

    struct Statistics
    {
        std::uint64_t errors{};
    } stats;

    struct History
    {
        struct Interval
        {
            Input sample;
        } newest;

        bool available{};

        Interval const * latest() const
        {
            __ESBMC_assert(available, "Successful completion retains the newest IMU interval");
            return &newest;
        }
    } history;

    Request request;
    std::optional<unsigned> supplied_model;
    unsigned input_identity{};
    std::uint64_t errors_before_process{}, errors_before_begin{};

    bool initialized() const { return initialized_value; }

    bool fault() const { return fault_value; }

    Statistics const & statistics() const { return stats; }

    History const & imu_history() const { return history; }

    Request const & model_request() const { return request; }

    void process_imu(Input const & sample, std::uint64_t now, Context context)
    {
        __ESBMC_assert(trace.process++ == 0 && !fault_value && trace.stage == 1,
                       "Current propagation occurs once after input capture and before observations");
        __ESBMC_assert(sample.identity == input_identity && now == clock_time && context.land == 11 &&
                           context.vehicle == 12,
                       "IMU and current context identities reach the session unchanged");
        trace.process_time = now;
        errors_before_process = stats.errors;
        stats.errors = nondet_time(); // Partial child commits are permitted.
        fault_value = process_fault;
        initialized_value = initialized_value || process_initializes;
        trace.post_process_fault = fault_value;
        trace.post_process_initialized = initialized_value;
    }

    bool output_healthy(std::uint64_t now)
    {
        __ESBMC_assert(trace.process == 1 && now == clock_time && now >= trace.process_time,
                       "Immediate output health is evaluated after the current IMU step");
        ++trace.healthy;
        return !fault_value && healthy_value;
    }

    void receive_gnss(Input sample, std::uint64_t now)
    {
        __ESBMC_assert(trace.ground == 1 && trace.magnetic == 0 && trace.begin == 0 && trace.gnss++ == 0 &&
                           sample.identity == 2 && now == clock_time,
                       "GNSS receipt uses the captured sample and callback arrival clock");
        trace.callback_time = now;
    }

    void receive_magnetic(Input sample, std::uint64_t now)
    {
        __ESBMC_assert(trace.ground == 1 && trace.barometer == 0 && trace.begin == 0 && trace.magnetic++ == 0 &&
                           sample.identity == 3 && now == clock_time,
                       "Magnetic receipt precedes fusion and keeps the callback clock");
        trace.callback_time = now;
    }

    void receive_barometer(Input sample, std::uint64_t now)
    {
        __ESBMC_assert(trace.ground == 1 && trace.begin == 0 && trace.barometer++ == 0 && sample.identity == 4 &&
                           now == clock_time,
                       "Barometer receipt precedes fusion and keeps the callback clock");
        trace.callback_time = now;
    }

    bool fusion_ready() const { return !fault_value && ready_value; }

    void begin_fusion()
    {
        __ESBMC_assert(trace.begin++ == 0 && fusion_ready() && trace.ground == 1,
                       "Delayed fusion starts once after current propagation and observation receipt");
        errors_before_begin = stats.errors;
        stats.errors = nondet_time();
        fault_value = begin_fault;
        trace.post_begin_fault = fault_value;
        trace.stage = 2;
    }

    bool complete_fusion(std::optional<unsigned> model)
    {
        __ESBMC_assert(trace.begin == 1 && trace.complete++ == 0, "Every started fusion has one completion attempt");
        supplied_model = model;
        // A faulted begin must still close the phase, but cannot succeed.
        bool const success = !fault_value && completion;
        fault_value = !success;
        history.available = success;
        stats.errors = nondet_time();
        trace.stage = 3;
        return success;
    }

    void update_bias_stability()
    {
        __ESBMC_assert(trace.changes == 1 && trace.bias++ == 0,
                       "Bias stability is evaluated after the status publication opportunity");
        trace.stage = 5;
    }
};

struct FormalEskf
{
    using ImuInput = Input;
    using magnetic_model_type = Model;

    struct InputUpdates
    {
        Input sample{1};
        bool imu{}, gps{}, magnetic{}, barometer{}, land{}, vehicle{};
    } updates;

    struct Subscription
    {
        bool unregistered{};

        void unregisterCallback()
        {
            __ESBMC_assert(!unregistered, "Unregister the input callback once");
            unregistered = true;
        }
    } m_imu_sub;

    Session m_session;
    bool exit{}, scheduled{}, read{}, refreshed{}, model_available{};
    bool join_succeeds{}, join_requested{}, cleaned{}, shutdown_error{};
    unsigned model_value{};
    Input m_gps{2}, m_mag{3}, m_baro{4};
    unsigned m_cycle_perf{0}, m_output_perf{1}, m_fusion_perf{2};
    std::uint64_t m_last_status{};

    bool should_exit() const { return exit; }

    bool ScheduleClearAndWait()
    {
        __ESBMC_assert(exit && m_imu_sub.unregistered && !join_requested, "Unregister before a single timer join");
        join_requested = true;
        return join_succeeds;
    }

    void PX4_ERR(char const *)
    {
        __ESBMC_assert(join_requested && !join_succeeds && !shutdown_error, "Report a failed timer join once");
        shutdown_error = true;
    }

    void exit_and_cleanup()
    {
        __ESBMC_assert(join_requested && join_succeeds && !cleaned, "Clean up once only after timer quiescence");
        cleaned = true;
    }

    void ScheduleDelayed(std::uint64_t delay)
    {
        __ESBMC_assert(delay == profile::backup_interval_us && !scheduled, "One configured backup schedule");
        scheduled = true;
    }

    void refresh_gnss_controls()
    {
        __ESBMC_assert(scheduled && !read && !refreshed, "GNSS controls refresh before capturing inputs");
        refreshed = true;
    }

    InputUpdates read_inputs()
    {
        __ESBMC_assert(refreshed && !read, "Inputs are captured once after control refresh");
        read = true;
        trace.stage = 1;
        return updates;
    }

    static Input decode_imu(Input sample) { return sample; }

    static Input decode_gnss(Input sample) { return sample; }

    static Input decode_magnetic(Input sample) { return sample; }

    static Input decode_barometer(Input sample) { return sample; }

    unsigned land_state() const { return 11; }

    unsigned vehicle_state() const { return 12; }

    void receive_ground_effect(InputUpdates const & input)
    {
        __ESBMC_assert(input.imu == updates.imu && trace.ground++ == 0 && trace.stage == 1,
                       "Context forwarding uses this callback snapshot before sensor receipt");
    }

    void publish_attitude(std::uint64_t now)
    {
        __ESBMC_assert(trace.process == 1 && trace.healthy == 1 && !m_session.fault() && trace.attitude++ == 0 &&
                           now == clock_time && trace.stage == 1,
                       "Fast attitude follows health checking and precedes delayed work");
    }

    std::optional<unsigned> lookup_magnetic_model(Request const & request)
    {
        __ESBMC_assert(&request == &m_session.request && request.required && !m_session.fault() && trace.begin == 1 &&
                           trace.provider++ == 0 && trace.complete == 0,
                       "Provider receives the active fusion request before completion");
        return model_available ? std::optional<unsigned>{model_value} : std::nullopt;
    }

    void update_innovations()
    {
        __ESBMC_assert(trace.stage == 1 || trace.stage == 3, "Innovation drain follows a session operation");
        ++trace.innovations;
    }

    void report_session_failure(std::uint64_t errors)
    {
        __ESBMC_assert(trace.innovations == trace.reports + 1 &&
                           errors == (trace.complete ? m_session.errors_before_begin : m_session.errors_before_process),
                       "Failure reporting follows the drain and compares the operation's original error count");
        ++trace.reports;
    }

    void publish(unsigned rates)
    {
        __ESBMC_assert(trace.complete == 1 && !m_session.fault() && trace.navigation++ == 0 &&
                           trace.reports == trace.innovations && rates == m_session.history.newest.sample.identity,
                       "Navigation follows successful completion and uses newest IMU rates");
    }

    void update_status_changes(std::uint64_t now)
    {
        __ESBMC_assert(trace.changes++ == 0 && now == clock_time, "Status changes use the callback clock");
        trace.callback_time = now;
        trace.stage = 4;
    }

    void publish_status(std::uint64_t now)
    {
        __ESBMC_assert(trace.changes == 1 && trace.bias == 0 && trace.status++ == 0 && now == trace.callback_time,
                       "Status publishes before current bias qualification changes");
        trace.status_time = now;
    }

    void update_diagnostics(std::uint64_t now)
    {
        __ESBMC_assert(trace.bias == 1 && trace.diagnostics++ == 0 && now == trace.callback_time,
                       "Diagnostics finish the callback using its captured clock");
        trace.diagnostic_time = now;
    }

    void Run();
    void process_imu(ImuInput const & sample);
    void advance_fusion();
};

#include "px4_callback.inc"
#include "px4_process.inc"
#include "px4_feedback.inc"
} // namespace

extern "C" void verify_module_protocol()
{
    trace = {};
    for (auto & balance : perf_balance)
    {
        balance = 0;
    }
    FormalEskf module;
    module.exit = nondet_bool();
    module.join_succeeds = nondet_bool();
    module.updates.imu = nondet_bool();
    module.updates.gps = nondet_bool();
    module.updates.magnetic = nondet_bool();
    module.updates.barometer = nondet_bool();
    module.updates.land = nondet_bool();
    module.updates.vehicle = nondet_bool();
    module.m_last_status = nondet_time();
    clock_time = nondet_time();
    __ESBMC_assume(clock_time >= module.m_last_status);
    module.model_available = nondet_bool();
    module.model_value = nondet_unsigned();
    auto & session = module.m_session;
    session.initialized_value = nondet_bool();
    session.fault_value = nondet_bool();
    session.ready_value = nondet_bool();
    session.healthy_value = nondet_bool();
    session.process_fault = nondet_bool();
    session.process_initializes = nondet_bool();
    session.begin_fault = nondet_bool();
    session.completion = nondet_bool();
    session.request = {nondet_bool(), nondet_unsigned()};
    session.stats.errors = nondet_time();
    session.history.newest.sample.identity = nondet_unsigned();
    session.input_identity = module.updates.sample.identity;
    bool const active = session.initialized();
    bool const fault = session.fault();
    auto const errors = session.stats.errors;
    auto const last_status = module.m_last_status;

    module.Run();

    for (auto const balance : perf_balance)
    {
        __ESBMC_assert(balance == 0, "All performance scopes balance");
    }
    __ESBMC_assert(module.exit == module.m_imu_sub.unregistered && module.exit == module.join_requested,
                   "Only shutdown unregisters and joins the timer");
    if (module.exit)
    {
        __ESBMC_assert(module.cleaned == module.join_succeeds && module.shutdown_error == !module.join_succeeds,
                       "Shutdown cleans up on success and retains the owner on failure");
        __ESBMC_assert(!module.scheduled && !module.read && !module.refreshed && trace.process == 0 &&
                           trace.changes == 0 && trace.diagnostics == 0 && session.initialized() == active &&
                           session.fault() == fault && session.stats.errors == errors &&
                           module.m_last_status == last_status,
                       "Exit preserves estimator and publication state");
        return;
    }
    bool const processed = module.updates.imu && !fault;
    bool const after_fault = processed ? session.process_fault : fault;
    bool const admitted = active && !after_fault;
    bool const began = admitted && module.updates.imu && session.ready_value;
    bool const supplied = began && !session.begin_fault && session.request.required;
    bool const completed = began && !session.begin_fault && session.completion;
    __ESBMC_assert(trace.process == unsigned(processed) && trace.healthy == unsigned(processed && active) &&
                       trace.attitude == unsigned(processed && active && !after_fault && session.healthy_value),
                   "Startup, faulted and active immediate paths remain distinct");
    __ESBMC_assert(trace.ground == unsigned(admitted) && trace.gnss == unsigned(admitted && module.updates.gps) &&
                       trace.magnetic == unsigned(admitted && module.updates.magnetic) &&
                       trace.barometer ==
                           unsigned(admitted && profile::height::barometer_enabled && module.updates.barometer),
                   "Only admitted new sensor arrivals are received; seed tick does not enqueue twice");
    __ESBMC_assert(trace.begin == unsigned(began) && trace.complete == unsigned(began) &&
                       trace.provider == unsigned(supplied) && trace.navigation == unsigned(completed),
                   "Fusion/provider/completion/publication preserve all failure branches");
    __ESBMC_assert(session.supplied_model.has_value() == (supplied && module.model_available),
                   "Absent or failed providers remain absent at completion");
    if (session.supplied_model)
    {
        __ESBMC_assert(*session.supplied_model == module.model_value, "Provider result is forwarded unchanged");
    }
    __ESBMC_assert(trace.innovations == unsigned(processed) + unsigned(began) && trace.reports == trace.innovations,
                   "Every attempted session operation drains and reports once");
    bool const status_due = trace.callback_time - last_status >= profile::status_interval_us;
    __ESBMC_assert(trace.status == unsigned(status_due) &&
                       module.m_last_status == (status_due ? trace.callback_time : last_status) && trace.changes == 1 &&
                       trace.bias == 1 && trace.diagnostics == 1,
                   "Status timing remains independent of fault; every live callback evaluates bias and diagnostics");
    __ESBMC_assert(session.fault() == (began ? !completed : after_fault), "Caller never clears a session fault");
}
