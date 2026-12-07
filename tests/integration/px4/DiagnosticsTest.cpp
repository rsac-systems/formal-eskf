// SPDX-License-Identifier: BSD-3-Clause
#include "ModuleTest.hpp"

#include <modules/logger/logger.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_attitude.h>
#include <array>
#include <bit>
#include <chrono>
#include <cstring>
#include <thread>
#include <unistd.h>

namespace formal_eskf::testing
{
namespace
{
template <typename Matrix> bool same_bits(Matrix const & a, Matrix const & b)
{
    for (std::size_t row = 0; row < Matrix::row_count; ++row)
    {
        for (std::size_t col = 0; col < Matrix::column_count; ++col)
        {
            if (std::bit_cast<std::uint64_t>(a(row, col)) != std::bit_cast<std::uint64_t>(b(row, col)))
            {
                return false;
            }
        }
    }
    return true;
}
} // namespace

void diagnostic_noninterference()
{
    FormalEskf reference, observed;
    expect(reference.init() && observed.init(), "initialize independent real owners before the shared input sequence");
    uORB::Publication<vehicle_imu_s> imu_pub{ORB_ID(vehicle_imu)};
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
    vehicle_imu_s imu{};
    imu.accel_device_id = 41;
    imu.gyro_device_id = 43;
    imu.delta_angle_dt = imu.delta_velocity_dt = 4000;
    imu.delta_velocity[2] = float(-9.80665 * .004);
    unsigned busy = 0, errors = 0;
    FormalEskf::Diagnostics view{};
    auto const initial_sequence = observed.m_diagnostics_sequence;
    for (unsigned step = 0; step < 1500; ++step)
    {
        clock_us += 4000;
        imu.timestamp = imu.timestamp_sample = clock_us;
        vehicle_land_detected_s land{};
        land.timestamp = clock_us;
        land.landed = land.at_rest = true;
        expect(imu_pub.publish(imu) && land_pub.publish(land), "both owners receive identical real input publications");
        reference.Run();
        bool const contend = step % 11 == 0, error = !contend && step % 17 == 0;
        if (contend)
        {
            expect(pthread_mutex_lock(&observed.m_diagnostics_mutex) == 0, "reader holds only the snapshot exchange");
            ++busy;
        }
        else if (error)
        {
            dependency_failures.trylock_mutex = &observed.m_diagnostics_mutex;
            ++errors;
        }
        observed.Run();
        dependency_failures.trylock_mutex = nullptr;
        if (contend)
        {
            expect(pthread_mutex_unlock(&observed.m_diagnostics_mutex) == 0, "release snapshot reader");
        }
        auto const & a = reference.m_session;
        auto const & b = observed.m_session;
        expect(!a.fault() && !b.fault() && same_bits(a.state().p_n, b.state().p_n) &&
                   same_bits(a.state().v_n, b.state().v_n) && same_bits(a.state().b_a, b.state().b_a) &&
                   same_bits(a.state().b_g, b.state().b_g) &&
                   same_bits(a.state().q_nb.coefficients(), b.state().q_nb.coefficients()) &&
                   same_bits(a.covariance(), b.covariance()) && a.fusion_time_us() == b.fusion_time_us() &&
                   a.output_predictor().current().time_us == b.output_predictor().current().time_us &&
                   same_bits(a.output_predictor().current().p_n, b.output_predictor().current().p_n) &&
                   a.resets().odometry_count == b.resets().odometry_count &&
                   a.statistics().predictions == b.statistics().predictions,
               "real snapshot contention/error cannot change committed trajectory, covariance, epochs or resets");
        auto const evaluations = b.accelerometer_stability().evaluation_us;
        auto const sequence = observed.m_diagnostics_sequence;
        for (unsigned read = 0; read < step % 5; ++read)
        {
            expect(observed.read_diagnostics(view), "read retained snapshot at varied consumer cadence");
            observed.publish_status(clock_us);
        }
        expect(b.accelerometer_stability().evaluation_us == evaluations && observed.m_diagnostics_sequence == sequence,
               "reads and extra publications earn neither monitor time nor new snapshot generations");
    }
    auto const & history_a = reference.m_session.m_output.m_history;
    auto const & history_b = observed.m_session.m_output.m_history;
    expect(history_a.entries() == history_b.entries() && history_a.get_oldest_index() == history_b.get_oldest_index(),
           "observer activity preserves retained history indexing");
    auto index = history_a.get_oldest_index();
    for (std::size_t entry = 0; entry < history_a.entries(); ++entry)
    {
        auto const & a = history_a[index];
        auto const & b = history_b[index];
        expect(a.time_us == b.time_us && a.start_time_us == b.start_time_us && same_bits(a.p_n, b.p_n) &&
                   same_bits(a.v_n, b.v_n) && same_bits(a.q_nb.coefficients(), b.q_nb.coefficients()),
               "every occupied output history slot preserves the same physical estimate");
        index = (index + 1) % history_a.get_length();
    }
    observed.update_diagnostics(clock_us);
    expect(observed.read_diagnostics(view) && view.skipped == busy + errors && view.exchange_errors == errors &&
               view.sequence == initial_sequence + 1501 && view.generation_loss == 0 &&
               view.publication_failures == 0 && view.session.zero_velocity.successes > 0,
           "distinct exchange counters accumulate across real successful fusion without masquerading as input loss");
}

void diagnostic_logger_loss()
{
    using ::px4::logger::Logger;
    using ::px4::logger::LogType;
    using ::px4::logger::LogWriter;
    ImuFixture input;
    uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
    auto advance = [&]()
    {
        vehicle_land_detected_s land{};
        land.timestamp = input.imu.timestamp_sample + 4000;
        land.landed = land.at_rest = true;
        expect(land_pub.publish(land), "provide stationary context for real initialization");
        input.step();
    };
    for (unsigned tick = 0; tick < 15000; ++tick)
    {
        advance();
    }
    expect(input.filter.m_session.capabilities(clock_us).attitude.available,
           "real refinement establishes valid attitude before testing consumer losses");
    Logger logger(LogWriter::BackendFile, 8192, 4000, nullptr, Logger::LogMode::while_armed, false, 1.f);
    char path[] = "/tmp/formal-eskf-logger-XXXXXX";
    int const file = mkstemp(path);
    expect(file >= 0, "create isolated logger output");
    if (file < 0)
    {
        return;
    }
    close(file);
    auto & writer = logger._writer;
    bool const opened = writer.start_log_file(LogType::Full, path);
    expect(opened, "actual PX4 file backend allocates its bounded buffer");
    if (!opened)
    {
        unlink(path);
        return;
    }
    // Deliberately do not start the disk thread yet: an explicit stalled writer.
    // The real logger write/buffer/dropout code runs while the real module progresses.
    uORB::Subscription slow{ORB_ID(vehicle_attitude)};
    vehicle_attitude_s attitude{};
    expect(slow.copy(&attitude), "prime the independent slow reader");
    unsigned missed = 0, dropped = 0;
    auto const predictions = input.filter.m_session.statistics().predictions;
    for (unsigned step = 0; step < 1000; ++step)
    {
        advance();
        if (step % 4 != 3)
        {
            continue;
        }
        auto const previous = slow.get_last_generation();
        expect(slow.update(&attitude), "slow reader consumes the actual latest module attitude");
        missed += slow.get_last_generation() - previous - 1;
        // This exercises buffer delivery, not the complete ULog header/schema writer.
        std::array<unsigned char, sizeof(attitude)> payload{};
        std::memcpy(payload.data(), &attitude, payload.size());
        writer.lock();
        dropped += !logger.write_message(LogType::Full, payload.data(), payload.size());
        writer.unlock();
    }
    auto const & stats = logger._statistics[static_cast<int>(LogType::Full)];
    expect(missed == 750 && dropped > 0 && stats.write_dropouts == 1 && stats.dropout_start != 0 &&
               input.filter.m_session.statistics().predictions == predictions + 1000 &&
               !input.filter.m_session.fault() && input.filter.m_generation_loss == 0 &&
               input.filter.m_publication_failures == 0,
           "slow-reader losses and one logger overflow episode do not imply IMU loss or module publication failure");

    // Clock remains frozen while the real disk thread runs; no race with the controlled clock.
    clock_us += 10000;
    int const started = writer._log_writer_file->thread_start();
    expect(started == 0, "start the actual disk writer to recover space");
    if (started == 0)
    {
        auto const deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
        bool drained = false;
        do
        {
            writer.notify();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            writer.lock();
            drained = writer.get_buffer_fill_count_file(LogType::Full) < 4096;
            writer.unlock();
        } while (!drained && std::chrono::steady_clock::now() < deadline);
        writer.lock();
        expect(drained && logger.write_message(LogType::Full, &attitude, sizeof(attitude)) &&
                   stats.write_dropouts == 1 && stats.dropout_start == 0 && stats.max_dropout_duration > 0,
               "actual successful write closes the logger dropout episode without clearing its count");
        writer.unlock();
        writer.thread_stop();
    }
    else
    {
        writer.stop_log_file(LogType::Full);
    }
    unlink(path);
}
} // namespace formal_eskf::testing
