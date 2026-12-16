#pragma once

#include <optional>
#include <string>
#include <utility>
#include <variant>

namespace ainstec::spatial {

enum class Status {
    OK, NOT_FOUND, INVALID_ARGUMENT, INVALID_STATE, BUSY, VERSION_MISMATCH,
    RESOURCE_EXHAUSTED, UNSUPPORTED, CAPABILITY_UNKNOWN, STREAM_DISABLED,
    DATA_MISSING, INVALID_DATA, EMPTY_FRAME, NO_VALID_DATA, NOT_READY, TIMEOUT,
    CANCELLED, CAPTURE_FAILED, DISCONNECTED, END_OF_STREAM, HISTORY_LOST,
    STALE_FRAME, CALIBRATION_UNAVAILABLE, TRANSFORM_UNAVAILABLE, UNSYNCHRONIZED
};

const char* status_name(Status status) noexcept;

struct Error {
    Status code;
    std::string message;
    std::string source_id, stream_epoch, snapshot_id, backend_code;

    Error(Status status, std::string reason)
        : code(status), message(std::move(reason)) {}
};

template<class T>
class [[nodiscard]] Result {
public:
    Result(T value) : result_(std::move(value)) {}
    Result(Error error) : result_(std::move(error)) {}
    bool ok() const noexcept { return std::holds_alternative<T>(result_); }
    explicit operator bool() const noexcept { return ok(); }
    const T& value() const & { return std::get<T>(result_); }
    T& value() & { return std::get<T>(result_); }
    T&& value() && { return std::get<T>(std::move(result_)); }
    const Error& error() const { return std::get<Error>(result_); }

private:
    std::variant<T, Error> result_;
};

template<>
class [[nodiscard]] Result<void> {
public:
    Result() = default;
    Result(Error error) : error_(std::move(error)) {}
    bool ok() const noexcept { return !error_; }
    explicit operator bool() const noexcept { return ok(); }
    const Error& error() const { return error_.value(); }

private:
    std::optional<Error> error_;
};

} // namespace ainstec::spatial
