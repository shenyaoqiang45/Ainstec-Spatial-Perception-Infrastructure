#include "internal.hpp"
#include "providers.hpp"

#include <algorithm>
#include <deque>

namespace ainstec::spatial {
namespace {

constexpr size_t kImuHistory = 4096;

struct FrameReaderImpl {
    std::mutex mu;
    std::condition_variable cv;
    uint32_t capacity = 2;
    bool closed = false;
    bool detached = false;
    Status terminal = Status::OK;
    uint64_t dropped_since_delivery = 0;
    std::deque<SpatialFrame> queue;
};

struct ImuReaderImpl {
    std::mutex mu;
    std::condition_variable cv;
    uint32_t capacity = 8;
    bool closed = false;
    bool detached = false;
    Status terminal = Status::OK;
    uint64_t dropped_since_delivery = 0;
    std::deque<ImuSample> queue;
};

class SessionImpl : public std::enable_shared_from_this<SessionImpl> {
public:
    SessionImpl(SourcePtr source, Capabilities capabilities)
        : source_(std::move(source)), capabilities_(std::move(capabilities)) {
        health_.source_id = capabilities_.source_id;
    }

    ~SessionImpl() { close(); }

    Capabilities capabilities() const { return capabilities_; }

    Result<StreamInfo> start(const StreamConfig& config) {
        std::unique_lock<std::mutex> lock(mu_);
        if (state_ == SessionState::CLOSED) return fail(Status::INVALID_STATE, "session is closed");
        if (state_ == SessionState::RUNNING) return fail(Status::INVALID_STATE, "session is already running");
        if (state_ == SessionState::FAILED)
            return last_error_ ? *last_error_ : fail(Status::INVALID_STATE, "session failed");

        auto profile = negotiate(config);
        if (!profile) return profile.error();

        join_workers(lock);
        epoch_ = new_id("epoch");
        profile_ = profile.value();
        mode_ = config.mode;
        target_hz_ = config.target_hz;
        sequence_ = 0;
        imu_sequence_ = 0;
        latest_.reset();
        imu_history_.clear();
        imu_lost_ = false;
        published_ = capture_failures_ = empty_frames_ = reader_drops_ = 0;
        last_success_.reset();
        last_error_.reset();
        cancel_ = false;
        manual_busy_ = false;
        pending_ticket_ = 0;
        discard_ticket_ = 0;
        manual_result_.reset();
        manual_error_.reset();
        imu_link_ = make_imu_link();

        auto started = source_->start(profile_, epoch_);
        if (!started) return started.error();

        state_ = SessionState::RUNNING;
        auto self = shared_from_this();
        worker_ = std::thread([self] { self->capture_loop(); });
        if (imu_link_.state == ImuState::ENABLED)
            imu_worker_ = std::thread([self] { self->imu_loop(); });

        StreamInfo info;
        info.source_id = capabilities_.source_id;
        info.stream_epoch = epoch_;
        info.profile = profile_;
        info.mode = mode_;
        return info;
    }

    Result<void> stop() {
        std::unique_lock<std::mutex> lock(mu_);
        return halt(lock, SessionState::STOPPED);
    }

    Result<void> close() {
        std::unique_lock<std::mutex> lock(mu_);
        if (state_ == SessionState::CLOSED) return {};
        halt(lock, SessionState::CLOSED);
        source_.reset();
        state_ = SessionState::CLOSED;
        return {};
    }

    Result<SpatialFrame> capture(uint32_t timeout_ms) {
        if (timeout_ms == 0)
            return fail(Status::INVALID_ARGUMENT, "capture timeout must be greater than zero");
        std::unique_lock<std::mutex> lock(mu_);
        auto ready = require_running();
        if (!ready) return ready.error();
        if (mode_ != Mode::MANUAL)
            return fail(Status::INVALID_STATE, "capture is only valid in manual mode");
        if (manual_busy_) return fail(Status::BUSY, "a manual capture is already in progress");

        manual_busy_ = true;
        const uint64_t ticket = ++request_id_;
        pending_ticket_ = ticket;
        manual_result_.reset();
        manual_error_.reset();
        cv_.notify_all();

        const bool signalled = cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&] {
            return (manual_result_ && manual_ticket_ == ticket) ||
                   (manual_error_ && manual_ticket_ == ticket) ||
                   state_ != SessionState::RUNNING;
        });
        manual_busy_ = false;

        if (manual_result_ && manual_ticket_ == ticket) {
            SpatialFrame frame = *manual_result_;
            manual_result_.reset();
            pending_ticket_ = 0;
            return frame;
        }
        if (manual_error_ && manual_ticket_ == ticket) {
            Error error = *manual_error_;
            manual_error_.reset();
            pending_ticket_ = 0;
            return error;
        }
        if (pending_ticket_ == ticket) {
            discard_ticket_ = ticket;
            pending_ticket_ = 0;
        }
        if (state_ == SessionState::ENDED) return fail(Status::END_OF_STREAM, "playback ended");
        if (state_ == SessionState::FAILED && last_error_) return *last_error_;
        if (state_ != SessionState::RUNNING) return fail(Status::CANCELLED, "capture cancelled");
        (void)signalled;
        return fail(Status::TIMEOUT, "capture timed out");
    }

    Result<SpatialFrame> latest(std::optional<uint32_t> max_age_ms) const {
        std::lock_guard<std::mutex> lock(mu_);
        auto ready = require_running();
        if (!ready) return ready.error();
        if (!latest_) return fail(Status::NOT_READY, "no frame has been published");
        if (max_age_ms) {
            const int64_t age = host_now().value_ns - latest_->time().received.value_ns;
            if (age > static_cast<int64_t>(*max_age_ms) * 1000000LL)
                return fail(Status::STALE_FRAME, "latest frame is older than max_age_ms");
        }
        return *latest_;
    }

    Result<FrameReader> subscribe_frames(uint32_t capacity) {
        if (capacity == 0) return fail(Status::INVALID_ARGUMENT, "reader capacity must be > 0");
        std::lock_guard<std::mutex> lock(mu_);
        auto ready = require_running();
        if (!ready) return ready.error();
        auto reader = std::make_shared<FrameReaderImpl>();
        reader->capacity = capacity;
        frame_readers_.push_back(reader);
        return FrameReader(reader);
    }

    Result<ImuReader> subscribe_imu(uint32_t capacity) {
        if (capacity == 0) return fail(Status::INVALID_ARGUMENT, "reader capacity must be > 0");
        std::lock_guard<std::mutex> lock(mu_);
        auto ready = require_running();
        if (!ready) return ready.error();
        auto imu = imu_enabled();
        if (!imu) return imu.error();
        auto reader = std::make_shared<ImuReaderImpl>();
        reader->capacity = capacity;
        imu_readers_.push_back(reader);
        return ImuReader(reader);
    }

    Result<std::vector<ImuSample>> imu_samples(const Instant& begin, const Instant& end,
                                               uint64_t max_error_ns) const {
        std::lock_guard<std::mutex> lock(mu_);
        auto ready = require_running();
        if (!ready) return ready.error();
        auto imu = imu_enabled();
        if (!imu) return imu.error();
        if (begin.clock_id.empty() || begin.clock_id != end.clock_id || begin.value_ns >= end.value_ns)
            return fail(Status::INVALID_ARGUMENT, "IMU window must be half-open in one clock");
        if (imu_history_.empty()) return fail(Status::NOT_READY, "no IMU sample has arrived");

        std::vector<std::pair<int64_t, ImuSample>> ordered;
        for (const auto& sample : imu_history_) {
            auto projected = project_time(sample.time, begin.clock_id, max_error_ns);
            if (!projected) return projected.error();
            ordered.push_back({projected.value().value_ns, sample});
        }
        std::sort(ordered.begin(), ordered.end(), [](const auto& a, const auto& b) {
            if (a.first != b.first) return a.first < b.first;
            return a.second.imu_sequence < b.second.imu_sequence;
        });

        if (imu_lost_ && ordered.front().first > begin.value_ns)
            return fail(Status::HISTORY_LOST, "IMU window starts before retained history");
        if (ordered.back().first < end.value_ns)
            return fail(Status::NOT_READY, "IMU window is not yet covered");

        std::vector<ImuSample> selected;
        for (const auto& item : ordered)
            if (item.first >= begin.value_ns && item.first < end.value_ns)
                selected.push_back(item.second);
        return selected;
    }

    Health health() const {
        std::lock_guard<std::mutex> lock(mu_);
        Health out;
        out.state = state_;
        out.source_id = capabilities_.source_id;
        if (!epoch_.empty()) out.stream_epoch = epoch_;
        out.published_frames = published_;
        out.capture_failures = capture_failures_;
        out.empty_frames = empty_frames_;
        out.reader_drops = reader_drops_;
        out.last_success = last_success_;
        out.last_error = last_error_;
        return out;
    }

private:
    Result<void> require_running() const {
        if (state_ == SessionState::RUNNING) return {};
        if (state_ == SessionState::ENDED) return fail(Status::END_OF_STREAM, "playback ended");
        if (state_ == SessionState::FAILED)
            return last_error_ ? *last_error_ : fail(Status::DISCONNECTED, "session failed");
        return fail(Status::INVALID_STATE, "session is not running");
    }

    Result<void> imu_enabled() const {
        const Support support = capabilities_.streams.at("imu");
        if (support == Support::UNSUPPORTED) return fail(Status::UNSUPPORTED, "source has no IMU");
        if (support == Support::CAPABILITY_UNKNOWN)
            return fail(Status::CAPABILITY_UNKNOWN, "IMU capability is unknown");
        if (!profile_.has("imu") || imu_link_.state != ImuState::ENABLED)
            return fail(Status::STREAM_DISABLED, "IMU stream is not enabled");
        return {};
    }

    ImuLink make_imu_link() const {
        ImuLink link;
        const Support support = capabilities_.streams.at("imu");
        if (support == Support::UNSUPPORTED) link.state = ImuState::UNSUPPORTED;
        else if (support == Support::CAPABILITY_UNKNOWN) link.state = ImuState::CAPABILITY_UNKNOWN;
        else if (!profile_.has("imu")) link.state = ImuState::STREAM_DISABLED;
        else {
            link.state = ImuState::ENABLED;
            link.frame_id = source_->imu_frame_id();
        }
        return link;
    }

    Result<Profile> negotiate(const StreamConfig& config) const {
        if (config.profile_id.empty()) return fail(Status::INVALID_ARGUMENT, "profile_id is empty");
        const Profile* found = nullptr;
        for (const auto& profile : capabilities_.profiles)
            if (profile.profile_id == config.profile_id) found = &profile;
        if (!found) return fail(Status::INVALID_ARGUMENT, "unknown profile_id");
        bool mode_ok = false;
        for (Mode mode : found->modes)
            if (mode == config.mode) mode_ok = true;
        if (!mode_ok) return fail(Status::UNSUPPORTED, "profile does not support the requested mode");
        if (config.mode == Mode::MANUAL && config.target_hz)
            return fail(Status::INVALID_ARGUMENT, "manual mode must not carry target_hz");
        if (config.target_hz && (!finite(*config.target_hz) || *config.target_hz <= 0.0))
            return fail(Status::INVALID_ARGUMENT, "target_hz must be finite and positive");
        bool visual = false;
        for (const auto& name : found->streams)
            if (name != "imu") visual = true;
        if (!visual) return fail(Status::INVALID_ARGUMENT, "profile must enable a visual stream");
        if (found->has("depth") && !found->depth_alignment)
            return fail(Status::INVALID_ARGUMENT, "depth profile must declare alignment");
        return *found;
    }

    void join_workers(std::unique_lock<std::mutex>& lock) {
        lock.unlock();
        if (worker_.joinable()) worker_.join();
        if (imu_worker_.joinable()) imu_worker_.join();
        lock.lock();
    }

    Result<void> halt(std::unique_lock<std::mutex>& lock, SessionState next) {
        if (state_ == SessionState::RUNNING || state_ == SessionState::ENDED ||
            state_ == SessionState::FAILED) {
            cancel_ = true;
            if (source_) source_->cancel();
            cv_.notify_all();
            join_workers(lock);
            if (source_) source_->stop();
        }
        detach_readers(Status::CANCELLED);
        if (manual_busy_ || pending_ticket_ != 0) {
            manual_error_ = fail(Status::CANCELLED, "session stopped");
            manual_ticket_ = pending_ticket_;
        }
        if (state_ != SessionState::CLOSED) state_ = next;
        cv_.notify_all();
        return {};
    }

    void detach_readers(Status reason) {
        for (auto& reader : frame_readers_) {
            std::lock_guard<std::mutex> lock(reader->mu);
            reader->detached = true;
            reader->terminal = reason;
            reader->cv.notify_all();
        }
        for (auto& reader : imu_readers_) {
            std::lock_guard<std::mutex> lock(reader->mu);
            reader->detached = true;
            reader->terminal = reason;
            reader->cv.notify_all();
        }
        frame_readers_.clear();
        imu_readers_.clear();
    }

    void end_readers(Status reason) {
        for (auto& reader : frame_readers_) {
            std::lock_guard<std::mutex> lock(reader->mu);
            reader->terminal = reason;
            reader->cv.notify_all();
        }
    }

    void capture_loop() {
        while (true) {
            std::unique_lock<std::mutex> lock(mu_);
            if (cancel_ || state_ != SessionState::RUNNING) return;
            uint64_t ticket = 0;
            if (mode_ == Mode::MANUAL) {
                cv_.wait(lock, [&] { return cancel_ || pending_ticket_ != 0 || state_ != SessionState::RUNNING; });
                if (cancel_ || state_ != SessionState::RUNNING) return;
                ticket = pending_ticket_;
            }
            const auto pace_start = std::chrono::steady_clock::now();
            lock.unlock();

            auto observation = source_->capture();

            lock.lock();
            if (cancel_) return;
            if (!observation) {
                on_error(observation.error(), ticket);
                if (state_ != SessionState::RUNNING) return;
                continue;
            }

            auto published = publish_observation(
                std::move(observation.value()), capabilities_, profile_, source_->kind(),
                capabilities_.source_id, epoch_, sequence_, imu_link_);
            if (!published) {
                on_error(published.error(), ticket);
                if (state_ != SessionState::RUNNING) return;
                continue;
            }
            if (ticket != 0 && ticket == discard_ticket_) {
                discard_ticket_ = 0;
                continue;
            }

            SpatialFrame frame(published.value());
            latest_ = frame;
            ++sequence_;
            ++published_;
            last_success_ = frame.time().received;
            fanout(frame);
            if (ticket != 0 && pending_ticket_ == ticket) {
                manual_result_ = frame;
                manual_ticket_ = ticket;
                pending_ticket_ = 0;
                cv_.notify_all();
            }
            if (mode_ == Mode::CONTINUOUS && target_hz_) {
                const auto period = std::chrono::duration<double>(1.0 / *target_hz_);
                const auto deadline = pace_start + std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
                lock.unlock();
                std::this_thread::sleep_until(deadline);
            }
        }
    }

    void on_error(Error error, uint64_t ticket) {
        error = with_ids(std::move(error), capabilities_.source_id, epoch_);
        last_error_ = error;
        if (error.code == Status::EMPTY_FRAME) ++empty_frames_;
        else if (error.code != Status::END_OF_STREAM && error.code != Status::CANCELLED)
            ++capture_failures_;

        if (error.code == Status::END_OF_STREAM) {
            state_ = SessionState::ENDED;
            end_readers(Status::END_OF_STREAM);
        } else if (error.code == Status::DISCONNECTED ||
                   (mode_ == Mode::CONTINUOUS &&
                    (error.code == Status::CAPTURE_FAILED || error.code == Status::INVALID_DATA))) {
            state_ = SessionState::FAILED;
            end_readers(error.code);
        }
        if (ticket != 0 && pending_ticket_ == ticket) {
            manual_error_ = error;
            manual_ticket_ = ticket;
            pending_ticket_ = 0;
        }
        cv_.notify_all();
    }

    void fanout(const SpatialFrame& frame) {
        for (auto& reader : frame_readers_) {
            std::lock_guard<std::mutex> lock(reader->mu);
            if (reader->closed || reader->detached) continue;
            if (reader->queue.size() >= reader->capacity) {
                reader->queue.pop_front();
                ++reader->dropped_since_delivery;
                ++reader_drops_;
            }
            reader->queue.push_back(frame);
            reader->cv.notify_all();
        }
    }

    void imu_loop() {
        while (true) {
            {
                std::lock_guard<std::mutex> lock(mu_);
                if (cancel_ || state_ != SessionState::RUNNING) return;
            }
            auto sample = source_->read_imu();
            std::lock_guard<std::mutex> lock(mu_);
            if (cancel_ || state_ != SessionState::RUNNING) return;
            if (!sample) {
                if (sample.error().code == Status::CANCELLED) return;
                last_error_ = with_ids(sample.error(), capabilities_.source_id, epoch_);
                continue;
            }
            ImuSample item = sample.value();
            item.source_id = capabilities_.source_id;
            item.stream_epoch = epoch_;
            item.imu_sequence = imu_sequence_++;
            if (imu_history_.size() >= kImuHistory) {
                imu_history_.pop_front();
                imu_lost_ = true;
            }
            imu_history_.push_back(item);
            for (auto& reader : imu_readers_) {
                std::lock_guard<std::mutex> reader_lock(reader->mu);
                if (reader->closed || reader->detached) continue;
                if (reader->queue.size() >= reader->capacity) {
                    reader->queue.pop_front();
                    ++reader->dropped_since_delivery;
                    ++reader_drops_;
                }
                reader->queue.push_back(item);
                reader->cv.notify_all();
            }
        }
    }

    mutable std::mutex mu_;
    std::condition_variable cv_;
    SourcePtr source_;
    Capabilities capabilities_;
    Profile profile_;
    Mode mode_ = Mode::MANUAL;
    std::optional<double> target_hz_;
    SessionState state_ = SessionState::OPEN;
    Id epoch_;
    uint64_t sequence_ = 0;
    uint64_t imu_sequence_ = 0;
    std::optional<SpatialFrame> latest_;
    ImuLink imu_link_;
    std::deque<ImuSample> imu_history_;
    bool imu_lost_ = false;
    bool cancel_ = false;
    bool manual_busy_ = false;
    uint64_t request_id_ = 0;
    uint64_t pending_ticket_ = 0;
    uint64_t discard_ticket_ = 0;
    uint64_t manual_ticket_ = 0;
    std::optional<SpatialFrame> manual_result_;
    std::optional<Error> manual_error_;
    std::thread worker_;
    std::thread imu_worker_;
    std::vector<std::shared_ptr<FrameReaderImpl>> frame_readers_;
    std::vector<std::shared_ptr<ImuReaderImpl>> imu_readers_;
    Health health_;
    uint64_t published_ = 0, capture_failures_ = 0, empty_frames_ = 0, reader_drops_ = 0;
    std::optional<Instant> last_success_;
    std::optional<Error> last_error_;
};

template<class Reader, class Item>
Result<Delivery<Item>> read_next(const std::shared_ptr<Reader>& reader, uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(reader->mu);
    if (reader->closed) return fail(Status::INVALID_STATE, "reader is closed");
    auto ready = [&] {
        return !reader->queue.empty() || reader->closed || reader->detached ||
               reader->terminal != Status::OK;
    };
    if (timeout_ms == 0) {
        if (!ready()) return fail(Status::TIMEOUT, "no item is available");
    } else if (!reader->cv.wait_for(lock, std::chrono::milliseconds(timeout_ms), ready)) {
        return fail(Status::TIMEOUT, "reader timed out");
    }
    if (!reader->queue.empty()) {
        Delivery<Item> delivery;
        delivery.item = std::move(reader->queue.front());
        reader->queue.pop_front();
        delivery.dropped_before = reader->dropped_since_delivery;
        reader->dropped_since_delivery = 0;
        return delivery;
    }
    if (reader->closed || reader->detached)
        return fail(reader->detached && !reader->closed ? Status::CANCELLED : Status::INVALID_STATE,
                    "reader wait was cancelled");
    return fail(reader->terminal, "reader stream ended");
}

std::shared_ptr<SessionImpl> as_impl(const std::shared_ptr<void>& impl) {
    return std::static_pointer_cast<SessionImpl>(impl);
}

Result<SourcePtr> open_source(const SourceRef& source) {
    if (source.locator.empty()) return fail(Status::INVALID_ARGUMENT, "source locator is empty");
    if (source.kind == SourceKind::MOCK) return providers::open_mock(source.locator);
    if (source.kind == SourceKind::PLAYBACK) return providers::open_playback(source.locator);
#ifdef AINSTEC_WITH_CAMSDK
    return providers::open_live(source.locator);
#else
    return fail(Status::UNSUPPORTED, "live camera adapter is not built");
#endif
}

} // namespace

FrameReader::FrameReader(std::shared_ptr<void> impl) : impl_(std::move(impl)) {}
ImuReader::ImuReader(std::shared_ptr<void> impl) : impl_(std::move(impl)) {}

Result<Delivery<SpatialFrame>> FrameReader::next(uint32_t timeout_ms) {
    if (!impl_) return fail(Status::INVALID_STATE, "reader is not open");
    return read_next<FrameReaderImpl, SpatialFrame>(std::static_pointer_cast<FrameReaderImpl>(impl_),
                                                    timeout_ms);
}

void FrameReader::close() {
    if (!impl_) return;
    auto reader = std::static_pointer_cast<FrameReaderImpl>(impl_);
    std::lock_guard<std::mutex> lock(reader->mu);
    reader->closed = true;
    reader->cv.notify_all();
}

bool FrameReader::open() const noexcept {
    if (!impl_) return false;
    auto reader = std::static_pointer_cast<FrameReaderImpl>(impl_);
    std::lock_guard<std::mutex> lock(reader->mu);
    return !reader->closed && !reader->detached;
}

Result<Delivery<ImuSample>> ImuReader::next(uint32_t timeout_ms) {
    if (!impl_) return fail(Status::INVALID_STATE, "reader is not open");
    return read_next<ImuReaderImpl, ImuSample>(std::static_pointer_cast<ImuReaderImpl>(impl_),
                                               timeout_ms);
}

void ImuReader::close() {
    if (!impl_) return;
    auto reader = std::static_pointer_cast<ImuReaderImpl>(impl_);
    std::lock_guard<std::mutex> lock(reader->mu);
    reader->closed = true;
    reader->cv.notify_all();
}

bool ImuReader::open() const noexcept {
    if (!impl_) return false;
    auto reader = std::static_pointer_cast<ImuReaderImpl>(impl_);
    std::lock_guard<std::mutex> lock(reader->mu);
    return !reader->closed && !reader->detached;
}

Session::Session(std::shared_ptr<void> impl) : impl_(std::move(impl)) {}
Session::~Session() {
    if (impl_) as_impl(impl_)->close();
}
Session::Session(Session&& other) noexcept : impl_(std::move(other.impl_)) {}
Session& Session::operator=(Session&& other) noexcept {
    if (this != &other) {
        if (impl_) as_impl(impl_)->close();
        impl_ = std::move(other.impl_);
    }
    return *this;
}

Capabilities Session::get_capabilities() const {
    return impl_ ? as_impl(impl_)->capabilities() : Capabilities{};
}
Result<StreamInfo> Session::start(const StreamConfig& config) {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->start(config);
}
Result<void> Session::stop() {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->stop();
}
Result<void> Session::close() {
    if (!impl_) return {};
    auto result = as_impl(impl_)->close();
    impl_.reset();
    return result;
}
Result<SpatialFrame> Session::capture(uint32_t timeout_ms) {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->capture(timeout_ms);
}
Result<SpatialFrame> Session::get_latest_frame(std::optional<uint32_t> max_age_ms) const {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->latest(max_age_ms);
}
Result<FrameReader> Session::subscribe_frames(uint32_t capacity) {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->subscribe_frames(capacity);
}
Result<ImuReader> Session::subscribe_imu(uint32_t capacity) {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->subscribe_imu(capacity);
}
Result<std::vector<ImuSample>> Session::get_imu_samples(const Instant& begin, const Instant& end,
                                                        uint64_t max_error_ns) const {
    if (!impl_) return fail(Status::INVALID_STATE, "session is empty");
    return as_impl(impl_)->imu_samples(begin, end, max_error_ns);
}
Health Session::get_health() const {
    return impl_ ? as_impl(impl_)->health() : Health{};
}

Result<std::vector<SourceInfo>> discover_sources(SourceKind kind, uint32_t timeout_ms) {
    if (kind == SourceKind::MOCK) return providers::discover_mock();
    if (kind == SourceKind::PLAYBACK)
        return fail(Status::INVALID_ARGUMENT, "playback sources are opened by path");
#ifdef AINSTEC_WITH_CAMSDK
    return providers::discover_live(timeout_ms);
#else
    (void)timeout_ms;
    return fail(Status::UNSUPPORTED, "live camera adapter is not built");
#endif
}

Result<Session> open_session(const SourceRef& source, Version api_version) {
    if (api_version.major != 1) return fail(Status::VERSION_MISMATCH, "API major version is not 1");
    auto opened = open_source(source);
    if (!opened) return opened.error();
    Capabilities capabilities = opened.value()->capabilities();
    capabilities.api_version = sdk_api_version();
    capabilities.schema_version = sdk_schema_version();
    capabilities.build_id = sdk_build_id();
    capabilities.features.scene_geometry = Support::SUPPORTED;
    capabilities.features.free_space = Support::SUPPORTED;
    capabilities.features.local_map = Support::SUPPORTED;
    auto impl = std::make_shared<SessionImpl>(std::move(opened.value()), std::move(capabilities));
    return Session(std::static_pointer_cast<void>(impl));
}

} // namespace ainstec::spatial
