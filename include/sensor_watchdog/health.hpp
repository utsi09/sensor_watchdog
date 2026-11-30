#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace sensor_watchdog
{

struct SensorConfig
{
    std::string id;

    std::size_t max_publishers = 1;

    bool diag_checked = false;
    double diag_timeout_sec = 3.0;
    int diag_error_level = 2;
};

enum class Fault
{
    NONE,
    NODE_NOT_VISIBLE,
    NO_PUBLISHER,
    DIAG_STALE,
    DIAG_ERROR,
    DUPLICATE
};

inline const char *to_string(Fault f)
{
    switch (f) {
    case Fault::NONE:             return "NONE";
    case Fault::NODE_NOT_VISIBLE: return "NODE_NOT_VISIBLE";
    case Fault::NO_PUBLISHER:     return "NO_PUBLISHER";
    case Fault::DIAG_STALE:       return "DIAG_STALE";
    case Fault::DIAG_ERROR:       return "DIAG_ERROR";
    case Fault::DUPLICATE:        return "DUPLICATE";
    }
    return "?";
}

constexpr Fault LAST_FAULT = Fault::DUPLICATE;

inline std::string join_faults(const std::vector<Fault> &faults)
{
    if (faults.empty())
        return "NONE";
    std::string out;
    for (Fault f : faults)
        out += std::string(out.empty() ? "" : "+") + to_string(f);
    return out;
}

inline bool has_fault(const std::vector<Fault> &faults, Fault f)
{
    return std::find(faults.begin(), faults.end(), f) != faults.end();
}

struct GraphView
{
    bool node_checked = false;
    std::size_t node_count = 1;
    std::size_t publishers = 1;

    bool node_visible() const { return !node_checked || node_count > 0; }
};

class Health
{
public:
    explicit Health(SensorConfig cfg) : cfg_(std::move(cfg)) {}

    const SensorConfig &config() const { return cfg_; }

    void reset(double now)
    {
        last_diag_ = now;
        level_ = 0;
        message_.clear();
        received_ = false;
    }

    void on_diag(double now, int level, std::string message)
    {
        last_diag_ = now;
        level_ = level;
        message_ = std::move(message);
        received_ = true;
        ++count_;
    }

    std::vector<Fault> diagnose_all(double now, const GraphView &g) const
    {
        if (!g.node_visible())
            return {Fault::NODE_NOT_VISIBLE};

        if (g.publishers == 0)
            return {Fault::NO_PUBLISHER};

        std::vector<Fault> out;

        if (g.publishers > cfg_.max_publishers || (g.node_checked && g.node_count > 1))
            out.push_back(Fault::DUPLICATE);

        if (cfg_.diag_checked) {
            if (now - last_diag_ > cfg_.diag_timeout_sec)
                out.push_back(Fault::DIAG_STALE);
            else if (level_ >= cfg_.diag_error_level)
                out.push_back(Fault::DIAG_ERROR);
        }

        return out;
    }

    Fault diagnose(double now, const GraphView &g) const
    {
        const auto all = diagnose_all(now, g);
        return all.empty() ? Fault::NONE : all.front();
    }

    double diag_age(double now) const { return now - last_diag_; }
    int diag_level() const { return level_; }
    const std::string &diag_message() const { return message_; }
    bool received() const { return received_; }
    uint64_t count() const { return count_; }

private:
    SensorConfig cfg_;

    double last_diag_ = 0.0;
    int level_ = 0;
    std::string message_;
    bool received_ = false;
    uint64_t count_ = 0;
};

enum class Step
{
    LIFECYCLE,
    SERVICE,
    POWER
};

inline const char *to_string(Step s)
{
    switch (s) {
    case Step::LIFECYCLE: return "lifecycle";
    case Step::SERVICE:   return "service";
    case Step::POWER:     return "power";
    }
    return "?";
}

inline bool parse_step(const std::string &name, Step &out)
{
    if (name == "lifecycle") { out = Step::LIFECYCLE; return true; }
    if (name == "service")   { out = Step::SERVICE;   return true; }
    if (name == "power")     { out = Step::POWER;     return true; }
    return false;
}

struct Policy
{
    double grace_sec = 10.0;
    double hold_sec = 1.0;
    double cooldown_sec = 30.0;
    int attempts_per_step = 2;
    double healthy_reset_sec = 600.0;
    std::vector<Step> ladder;
};

enum class Verdict
{
    GRACE,
    HEALTHY,
    HOLDING,
    COOLDOWN,
    ACT,
    EXHAUSTED
};

inline const char *to_string(Verdict v)
{
    switch (v) {
    case Verdict::GRACE:     return "GRACE";
    case Verdict::HEALTHY:   return "HEALTHY";
    case Verdict::HOLDING:   return "HOLDING";
    case Verdict::COOLDOWN:  return "COOLDOWN";
    case Verdict::ACT:       return "ACT";
    case Verdict::EXHAUSTED: return "EXHAUSTED";
    }
    return "?";
}

class Ladder
{
public:
    explicit Ladder(Policy p) : policy_(std::move(p)) {}

    const Policy &policy() const { return policy_; }

    void reset(double now) { grace_until_ = now + policy_.grace_sec; }

    Verdict evaluate(double now, Fault fault)
    {
        return evaluate(now, fault, policy_.hold_sec);
    }

    Verdict evaluate(double now, Fault fault, double hold_sec)
    {
        if (now < grace_until_)
            return Verdict::GRACE;

        if (fault == Fault::NONE) {
            bad_since_ = -1.0;

            if (healthy_since_ < 0.0)
                healthy_since_ = now;

            if (now - healthy_since_ >= policy_.healthy_reset_sec) {
                step_ = 0;
                attempts_ = 0;
                exhausted_ = false;
            }
            return Verdict::HEALTHY;
        }

        healthy_since_ = -1.0;

        if (bad_since_ < 0.0)
            bad_since_ = now;

        if (exhausted_ || policy_.ladder.empty())
            return Verdict::EXHAUSTED;

        if (now - bad_since_ < hold_sec)
            return Verdict::HOLDING;

        if (now < next_action_)
            return Verdict::COOLDOWN;

        return Verdict::ACT;
    }

    Step current() const { return policy_.ladder[step_]; }
    int attempts() const { return attempts_; }
    int total_actions() const { return total_; }
    std::size_t step_index() const { return step_; }
    bool exhausted() const { return exhausted_; }
    double bad_since() const { return bad_since_; }

    void on_action_started(double  )
    {
        ++attempts_;
        ++total_;
        bad_since_ = -1.0;
        healthy_since_ = -1.0;
    }

    void defer(double now)
    {
        grace_until_ = now + policy_.grace_sec;
        next_action_ = now + policy_.cooldown_sec;
        bad_since_ = -1.0;
        healthy_since_ = -1.0;
    }

    void on_action_finished(double now)
    {
        grace_until_ = now + policy_.grace_sec;
        next_action_ = now + policy_.cooldown_sec;

        if (attempts_ >= policy_.attempts_per_step) {
            attempts_ = 0;
            if (step_ + 1 < policy_.ladder.size())
                ++step_;
            else
                exhausted_ = true;
        }
    }

private:
    Policy policy_;

    double grace_until_ = 0.0;
    double next_action_ = 0.0;
    double bad_since_ = -1.0;
    double healthy_since_ = -1.0;

    std::size_t step_ = 0;
    int attempts_ = 0;
    int total_ = 0;
    bool exhausted_ = false;
};

inline bool common_cause(std::vector<double> bad_since, int min_count, double window)
{
    bad_since.erase(
        std::remove_if(bad_since.begin(), bad_since.end(),
                       [](double t) { return t < 0.0; }),
        bad_since.end());

    if (min_count < 2 || static_cast<int>(bad_since.size()) < min_count)
        return false;

    std::sort(bad_since.begin(), bad_since.end());

    const std::size_t k = static_cast<std::size_t>(min_count);
    for (std::size_t i = 0; i + k - 1 < bad_since.size(); ++i) {
        if (bad_since[i + k - 1] - bad_since[i] <= window)
            return true;
    }
    return false;
}

inline bool common_cause_by_domain(
    const std::vector<std::pair<std::string, double>> &domains, int min_count, double window)
{
    std::vector<std::pair<std::string, double>> latest;
    for (const auto &d : domains) {
        if (d.second < 0.0)
            continue;
        auto it = std::find_if(latest.begin(), latest.end(),
                               [&](const auto &e) { return e.first == d.first; });
        if (it == latest.end())
            latest.emplace_back(d.first, d.second);
        else
            it->second = std::max(it->second, d.second);
    }

    std::vector<double> bad_since;
    for (const auto &e : latest)
        bad_since.push_back(e.second);
    return common_cause(bad_since, min_count, window);
}

}
