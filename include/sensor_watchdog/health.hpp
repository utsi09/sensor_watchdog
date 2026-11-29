#pragma once
// 판정 로직. ROS 안 써서 test/test_health.cpp 로 따로 테스트 가능
// 센서 토픽을 구독 안 해서, 발행자는 살아 있는데 데이터만 멈춘 건 드라이버 diag 가 없으면 못 잡음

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

    std::size_t max_publishers = 1;   // 넘으면 DUPLICATE

    bool diag_checked = false;        // diag_names 설정 여부
    double diag_timeout_sec = 3.0;    // 넘으면 DIAG_STALE
    int diag_error_level = 2;         // 이 level 이상이면 DIAG_ERROR
};

enum class Fault
{
    NONE,
    NODE_NOT_VISIBLE,   // 노드가 그래프에 없음
    NO_PUBLISHER,       // 발행자 없음
    DIAG_STALE,         // diag 보고가 끊김
    DIAG_ERROR,         // diag 가 ERROR
    DUPLICATE           // 발행자나 노드가 둘 이상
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

// "A+B+C" 꼴로 합침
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

// 노드 쪽에서 채워서 넘겨줌
struct GraphView
{
    bool node_checked = false;
    std::size_t node_count = 1;  // 0 = 없음, 2 이상 = 중복
    std::size_t publishers = 1;  // count_publishers(topic)

    bool node_visible() const { return !node_checked || node_count > 0; }
};

class Health
{
public:
    explicit Health(SensorConfig cfg) : cfg_(std::move(cfg)) {}

    const SensorConfig &config() const { return cfg_; }

    // 재시작 직후 초기화. diag 는 방금 본 걸로 쳐서 바로 STALE 이 안 되게 함
    void reset(double now)
    {
        last_diag_ = now;
        level_ = 0;
        message_.clear();
        received_ = false;
    }

    // level 은 관련 status 중 제일 나쁜 값
    void on_diag(double now, int level, std::string message)
    {
        last_diag_ = now;
        level_ = level;
        message_ = std::move(message);
        received_ = true;
        ++count_;
    }

    // 해당되는 고장 전부 반환. 노드/발행자가 없으면 그 고장 하나만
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

// 복구 단계. 가벼운 것부터
enum class Step
{
    LIFECYCLE,   // deactivate -> activate
    SERVICE,     // systemctl restart
    POWER        // 전원 리셋 스크립트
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
    double grace_sec = 10.0;          // 시작/재시작 직후 유예
    double hold_sec = 1.0;            // 고장이 이만큼 지속돼야 행동
    double cooldown_sec = 30.0;       // 다음 행동까지 최소 간격
    int attempts_per_step = 2;
    double healthy_reset_sec = 600.0; // 이만큼 정상이면 처음으로
    std::vector<Step> ladder;         // 비어 있으면 감시만
};

enum class Verdict
{
    GRACE,
    HEALTHY,
    HOLDING,    // hold_sec 아직 안 지남
    COOLDOWN,   // 직전 행동 후 대기
    ACT,        // 지금 실행할 차례
    EXHAUSTED   // 다 해봤는데 안 됨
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

    // 고장 종류마다 hold 를 다르게 줄 수 있음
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

    void on_action_started(double /*now*/)
    {
        ++attempts_;
        ++total_;
        bad_since_ = -1.0;
        healthy_since_ = -1.0;
    }

    // 같은 유닛의 다른 센서가 재시작했을 때. 시도 횟수는 안 올림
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

// window 초 안에 min_count 개 이상 같이 죽었으면 true (센서 탓 아님)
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

// 유닛 기준 공통 원인 판정. 유닛마다 가장 최근 고장 시각 하나만 씀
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

}  // namespace sensor_watchdog
