#pragma once

#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstdlib>
#include <string>
#include <string_view>

namespace ec801e {

inline bool TryParseAtDecimal(const std::string& field, double& value) {
    if (field.find('.') == std::string::npos) {
        return false;
    }
    char* end = nullptr;
    const char* start = field.c_str();
    const int saved_errno = errno;
    errno = 0;
    const double parsed = std::strtod(start, &end);
    const bool valid = end != start && end == start + field.size() &&
        errno != ERANGE && std::isfinite(parsed);
    errno = saved_errno;
    if (valid) {
        value = parsed;
    }
    return valid;
}

inline bool IsQirdMetadataRequest(std::string_view command) {
    return command == "AT+QIRD=?" ||
        (command.substr(0, 8) == "AT+QIRD=" && command.size() > 10 &&
         command.substr(command.size() - 2) == ",0");
}

enum class QirdStatus { Incomplete, Malformed, Metadata, Data };

struct QirdResponse {
    QirdStatus status;
    size_t consumed = 0;
    size_t payload_offset = 0;
    size_t payload_size = 0;
    bool inline_data = false;
};

// The input starts at "+QIRD: ". Only the first delimiter belongs to the
// header. The raw body may itself contain commas, CRLF, or binary bytes.
inline QirdResponse ParseEc801eQird(std::string_view input, bool metadata_request) {
    constexpr size_t kPrefixSize = 7;
    constexpr unsigned kMaxReadLength = 1500;
    if (metadata_request) {
        return {QirdStatus::Metadata};
    }
    const size_t separator = input.find_first_of(",\r\n", kPrefixSize);
    if (separator == std::string_view::npos) {
        return {QirdStatus::Incomplete};
    }
    const bool inline_data = input[separator] == ',';
    if (!inline_data && input.size() - separator < 2) {
        return {QirdStatus::Incomplete};
    }

    unsigned length = 0;
    const char* end = input.data() + separator;
    const auto result = std::from_chars(input.data() + kPrefixSize, end, length);
    if (result.ec != std::errc{} || result.ptr != end || length > kMaxReadLength ||
        (!inline_data && input.substr(separator, 2) != "\r\n")) {
        const size_t line_end = input.find("\r\n", separator);
        return line_end == std::string_view::npos
            ? QirdResponse{QirdStatus::Incomplete}
            : QirdResponse{QirdStatus::Malformed, line_end + 2};
    }

    const size_t offset = separator + (inline_data ? 1 : 2);
    const size_t payload_end = offset + length;
    const size_t response_end = payload_end + ((inline_data || length > 0) ? 2 : 0);
    if (input.size() < response_end) {
        return {QirdStatus::Incomplete};
    }
    if (response_end != payload_end && input.substr(payload_end, 2) != "\r\n") {
        // Drop the damaged payload and leave the following AT line for the
        // normal parser. The TCP task will retry an unparsed read.
        return {QirdStatus::Malformed, payload_end};
    }
    return {QirdStatus::Data, response_end, offset, length, inline_data};
}

}  // namespace ec801e
