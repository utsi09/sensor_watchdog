#include "sensor_watchdog/cdr_header.hpp"
#include "sensor_watchdog/health.hpp"

#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace sensor_watchdog;

static int failures = 0;

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);    \
            ++failures;                                                    \
        }                                                                  \
    } while (0)

static SensorConfig graph_only_cfg()
{
    SensorConfig c;
    c.id = "lidar";
    c.diag_checked = false;
    return c;
}

static SensorConfig diag_cfg(int error_level = 2)
{
    SensorConfig c;
    c.id = "gps";
    c.diag_checked = true;
    c.diag_timeout_sec = 3.0;
    c.diag_error_level = error_level;
    return c;
}

static void test_cdr()
{
    const uint8_t le[] = {0x00, 0x01, 0x00, 0x00,
                          0x78, 0x56, 0x34, 0x12,
                          0xF0, 0xDE, 0xBC, 0x9A,
                          0x00};
    auto s = read_header_stamp(le, sizeof(le));
    CHECK(s.has_value());
    CHECK(s->sec == 0x12345678);
    CHECK(s->nanosec == 0x9ABCDEF0u);

    const uint8_t be[] = {0x00, 0x00, 0x00, 0x00,
                          0x12, 0x34, 0x56, 0x78,
                          0x9A, 0xBC, 0xDE, 0xF0};
    auto b = read_header_stamp(be, sizeof(be));
    CHECK(b.has_value());
    CHECK(b->sec == 0x12345678);
    CHECK(b->nanosec == 0x9ABCDEF0u);

    CHECK(!read_header_stamp(le, 11).has_value());
    const uint8_t bad[] = {0x00, 0x02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    CHECK(!read_header_stamp(bad, sizeof(bad)).has_value());
}

static void test_graph_only_healthy()
{
    Health h(graph_only_cfg());
    h.reset(0.0);
    GraphView g;
    CHECK(h.diagnose(0.1, g) == Fault::NONE);
    CHECK(h.diagnose(100.0, g) == Fault::NONE);
    CHECK(h.diagnose_all(100.0, g).empty());
}

static void test_graph_faults()
{
    Health h(graph_only_cfg());
    h.reset(0.0);
    GraphView g;
    g.node_checked = true;
    g.node_count = 0;
    CHECK(!g.node_visible());
    CHECK(h.diagnose(2.0, g) == Fault::NODE_NOT_VISIBLE);

    g.node_count = 1;
    g.publishers = 0;
    CHECK(h.diagnose(2.0, g) == Fault::NO_PUBLISHER);

    g.publishers = 1;
    CHECK(h.diagnose(2.0, g) == Fault::NONE);

    g.node_checked = false;
    g.node_count = 0;
    g.publishers = 0;
    CHECK(g.node_visible());
    CHECK(h.diagnose(2.0, g) == Fault::NO_PUBLISHER);
}

static void test_duplicate()
{
    Health h(graph_only_cfg());
    h.reset(0.0);
    GraphView g;
    g.publishers = 2;
    CHECK(h.diagnose(1.0, g) == Fault::DUPLICATE);

    g.publishers = 1;
    g.node_checked = true;
    g.node_count = 2;
    CHECK(h.diagnose(1.0, g) == Fault::DUPLICATE);

    g.node_checked = false;
    CHECK(h.diagnose(1.0, g) == Fault::NONE);

    SensorConfig c = graph_only_cfg();
    c.max_publishers = 2;
    Health h2(c);
    h2.reset(0.0);
    GraphView g2;
    g2.publishers = 2;
    CHECK(h2.diagnose(1.0, g2) == Fault::NONE);
    g2.publishers = 3;
    CHECK(h2.diagnose(1.0, g2) == Fault::DUPLICATE);

    GraphView g3;
    g3.node_checked = true;
    g3.node_count = 2;
    g3.publishers = 0;
    CHECK(h.diagnose(1.0, g3) == Fault::NO_PUBLISHER);
}

static void test_duplicate_with_diag()
{
    Health h(diag_cfg());
    h.reset(0.0);
    h.on_diag(1.0, 2, "error");
    GraphView g;
    g.publishers = 2;
    const auto all = h.diagnose_all(1.5, g);
    CHECK(all.size() == 2);
    CHECK(all[0] == Fault::DUPLICATE && all[1] == Fault::DIAG_ERROR);
    CHECK(join_faults(all) == "DUPLICATE+DIAG_ERROR");
    CHECK(has_fault(all, Fault::DUPLICATE));
    CHECK(!has_fault(all, Fault::DIAG_STALE));
}

static void test_graph_before_diag()
{
    Health h(diag_cfg());
    h.reset(0.0);
    h.on_diag(1.0, 2, "driver says error");
    GraphView g;
    g.publishers = 0;
    const auto all = h.diagnose_all(1.5, g);
    CHECK(all.size() == 1 && all.front() == Fault::NO_PUBLISHER);
}

static void test_diag_stale()
{
    Health h(diag_cfg());
    h.reset(0.0);
    GraphView g;
    CHECK(h.diagnose(2.9, g) == Fault::NONE);
    CHECK(h.diagnose(3.1, g) == Fault::DIAG_STALE);
    CHECK(!h.received());

    h.on_diag(4.0, 0, "ok");
    CHECK(h.received());
    CHECK(h.diagnose(6.9, g) == Fault::NONE);
    CHECK(h.diagnose(7.1, g) == Fault::DIAG_STALE);
    CHECK(h.diag_age(7.1) > 3.0);
}

static void test_diag_error()
{
    Health h(diag_cfg());
    h.reset(0.0);
    GraphView g;
    h.on_diag(1.0, 2, "no events in window");
    CHECK(h.diagnose(1.5, g) == Fault::DIAG_ERROR);
    CHECK(h.diag_level() == 2);
    CHECK(h.diag_message() == "no events in window");

    h.on_diag(2.0, 1, "slow");
    CHECK(h.diagnose(2.5, g) == Fault::NONE);

    h.on_diag(3.0, 0, "ok");
    CHECK(h.diagnose(3.5, g) == Fault::NONE);

    h.on_diag(4.0, 3, "stale");
    CHECK(h.diagnose(4.5, g) == Fault::DIAG_ERROR);
}

static void test_diag_error_level_warn()
{
    Health h(diag_cfg(1));
    h.reset(0.0);
    GraphView g;
    h.on_diag(1.0, 1, "warn");
    CHECK(h.diagnose(1.5, g) == Fault::DIAG_ERROR);
    h.on_diag(2.0, 0, "ok");
    CHECK(h.diagnose(2.5, g) == Fault::NONE);
}

static void test_diag_stale_over_error()
{
    Health h(diag_cfg());
    h.reset(0.0);
    GraphView g;
    h.on_diag(1.0, 2, "error");
    CHECK(h.diagnose(2.0, g) == Fault::DIAG_ERROR);
    CHECK(h.diagnose(4.5, g) == Fault::DIAG_STALE);
}

static void test_reset_clears_diag()
{
    Health h(diag_cfg());
    h.reset(0.0);
    GraphView g;
    h.on_diag(1.0, 2, "error");
    CHECK(h.diagnose(1.5, g) == Fault::DIAG_ERROR);
    h.reset(10.0);
    CHECK(h.diagnose(10.5, g) == Fault::NONE);
    CHECK(h.diag_level() == 0);
    CHECK(h.diagnose(13.5, g) == Fault::DIAG_STALE);
}

static void test_join_faults()
{
    CHECK(join_faults({}) == "NONE");
    CHECK(join_faults({Fault::NO_PUBLISHER}) == "NO_PUBLISHER");
    CHECK(join_faults({Fault::DIAG_STALE, Fault::DIAG_ERROR}) == "DIAG_STALE+DIAG_ERROR");
    for (int i = 0; i <= static_cast<int>(LAST_FAULT); ++i)
        CHECK(std::string(to_string(static_cast<Fault>(i))) != "?");
}

static Policy policy_two_steps()
{
    Policy p;
    p.grace_sec = 10.0;
    p.hold_sec = 1.0;
    p.cooldown_sec = 30.0;
    p.attempts_per_step = 2;
    p.healthy_reset_sec = 600.0;
    p.ladder = {Step::SERVICE, Step::POWER};
    return p;
}

static void test_ladder_flow()
{
    Ladder l(policy_two_steps());
    l.reset(0.0);

    CHECK(l.evaluate(5.0, Fault::NO_PUBLISHER) == Verdict::GRACE);

    CHECK(l.evaluate(10.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(10.5, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(11.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    CHECK(l.current() == Step::SERVICE);
    CHECK(l.bad_since() == 10.0);

    l.on_action_started(11.0);
    l.on_action_finished(14.0);
    CHECK(l.attempts() == 1);
    CHECK(l.total_actions() == 1);

    CHECK(l.evaluate(20.0, Fault::NO_PUBLISHER) == Verdict::GRACE);
    CHECK(l.evaluate(24.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(26.0, Fault::NO_PUBLISHER) == Verdict::COOLDOWN);
    CHECK(l.evaluate(44.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    CHECK(l.current() == Step::SERVICE);

    l.on_action_started(44.0);
    l.on_action_finished(47.0);
    CHECK(l.current() == Step::POWER);
    CHECK(l.attempts() == 0);

    CHECK(l.evaluate(80.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(81.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    l.on_action_started(81.0);
    l.on_action_finished(100.0);
    CHECK(l.evaluate(140.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(141.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    l.on_action_started(141.0);
    l.on_action_finished(160.0);
    CHECK(l.exhausted());
    CHECK(l.evaluate(200.0, Fault::NO_PUBLISHER) == Verdict::EXHAUSTED);
    CHECK(l.total_actions() == 4);

    CHECK(l.evaluate(300.0, Fault::NONE) == Verdict::HEALTHY);
    CHECK(l.evaluate(899.0, Fault::NONE) == Verdict::HEALTHY);
    CHECK(l.exhausted());
    CHECK(l.evaluate(900.0, Fault::NONE) == Verdict::HEALTHY);
    CHECK(!l.exhausted());
    CHECK(l.step_index() == 0);
}

static void test_ladder_recovers_between()
{
    Ladder l(policy_two_steps());
    l.reset(0.0);
    CHECK(l.evaluate(11.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(12.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    l.on_action_started(12.0);
    l.on_action_finished(15.0);
    CHECK(l.evaluate(30.0, Fault::NONE) == Verdict::HEALTHY);
    CHECK(l.evaluate(100.0, Fault::NONE) == Verdict::HEALTHY);
    CHECK(l.evaluate(200.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(201.0, Fault::NO_PUBLISHER) == Verdict::ACT);
    CHECK(l.current() == Step::SERVICE);
    CHECK(l.attempts() == 1);
}

static void test_ladder_per_fault_hold()
{
    Ladder l(policy_two_steps());
    l.reset(0.0);
    CHECK(l.evaluate(20.0, Fault::DIAG_ERROR, 10.0) == Verdict::HOLDING);
    CHECK(l.evaluate(29.9, Fault::DIAG_ERROR, 10.0) == Verdict::HOLDING);
    CHECK(l.evaluate(30.0, Fault::DIAG_ERROR, 10.0) == Verdict::ACT);
}

static void test_ladder_empty()
{
    Policy p = policy_two_steps();
    p.ladder.clear();
    Ladder l(p);
    l.reset(0.0);
    CHECK(l.evaluate(20.0, Fault::NO_PUBLISHER) == Verdict::EXHAUSTED);
    CHECK(l.evaluate(21.0, Fault::NONE) == Verdict::HEALTHY);
}

static void test_ladder_defer()
{
    Policy p;
    p.grace_sec = 10.0;
    p.hold_sec = 2.0;
    p.cooldown_sec = 30.0;
    p.ladder = {Step::SERVICE};
    Ladder l(p);
    l.reset(0.0);

    CHECK(l.evaluate(15.0, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(17.0, Fault::NO_PUBLISHER) == Verdict::ACT);

    l.defer(20.0);
    CHECK(l.evaluate(25.0, Fault::NO_PUBLISHER) == Verdict::GRACE);
    CHECK(l.attempts() == 0);
    CHECK(l.bad_since() < 0.0);

    CHECK(l.evaluate(30.5, Fault::NO_PUBLISHER) == Verdict::HOLDING);
    CHECK(l.evaluate(33.0, Fault::NO_PUBLISHER) == Verdict::COOLDOWN);
    CHECK(l.evaluate(50.0, Fault::NO_PUBLISHER) == Verdict::ACT);
}

static void test_common_cause()
{
    CHECK(common_cause({10.0, 11.5, -1.0}, 2, 3.0));
    CHECK(!common_cause({10.0, 20.0, -1.0}, 2, 3.0));
    CHECK(!common_cause({10.0, -1.0, -1.0}, 2, 3.0));
    CHECK(!common_cause({10.0, 11.0, -1.0}, 3, 3.0));
    CHECK(common_cause({10.0, 11.0, 12.9}, 3, 3.0));
    CHECK(!common_cause({10.0, 10.0, 10.0}, 1, 3.0));
}

static void test_common_cause_by_domain()
{
    CHECK(!common_cause_by_domain(
        {{"lidar", 10.0}, {"lidar", 10.1}, {"lidar", 10.2}, {"lidar", 10.3}, {"gps", -1.0}},
        2, 3.0));
    CHECK(common_cause_by_domain(
        {{"lidar", 10.0}, {"lidar", 10.1}, {"lidar", -1.0}, {"lidar", -1.0}, {"gps", 12.0}},
        2, 3.0));
    CHECK(common_cause_by_domain(
        {{"lidar", 10.0}, {"lidar", 40.0}, {"lidar", 40.0}, {"gps", 40.2}},
        2, 3.0));
    CHECK(!common_cause_by_domain(
        {{"lidar", 10.0}, {"lidar", 10.0}, {"gps", 14.0}},
        2, 3.0));
    CHECK(!common_cause_by_domain({{"lidar", 10.0}, {"gps", 10.0}}, 3, 3.0));
}

static void test_parse_step()
{
    Step s;
    CHECK(parse_step("lifecycle", s) && s == Step::LIFECYCLE);
    CHECK(parse_step("service", s) && s == Step::SERVICE);
    CHECK(parse_step("power", s) && s == Step::POWER);
    CHECK(!parse_step("reboot", s));
}

static void test_cdr_first_int()
{
    const uint8_t b[] = {0x00, 0x01, 0x00, 0x00, 0x01};
    auto v = read_first_int(b, sizeof(b), false, 1);
    CHECK(v.has_value() && *v == 1);

    const uint8_t g[] = {0x00, 0x01, 0x00, 0x00,
                         0x10, 0x00, 0x00, 0x00,
                         0x20, 0x00, 0x00, 0x00,
                         0x01, 0x00, 0x00, 0x00,
                         0x00,
                         22};
    auto gear = read_first_int(g, sizeof(g), true, 1);
    CHECK(gear.has_value() && *gear == 22);

    const uint8_t g4[] = {0x00, 0x01, 0x00, 0x00,
                          0, 0, 0, 0,  0, 0, 0, 0,
                          0x01, 0, 0, 0,  0x00,
                          0xAA, 0xBB, 0xCC,
                          0x05, 0x00, 0x00, 0x00};
    auto v4 = read_first_int(g4, sizeof(g4), true, 4);
    CHECK(v4.has_value() && *v4 == 5);

    CHECK(!read_first_int(g4, sizeof(g4) - 1, true, 4).has_value());

    const uint8_t gr[] = {0x00, 0x01, 0x00, 0x00,
                          0x10, 0x00, 0x00, 0x00,
                          0x20, 0x00, 0x00, 0x00,
                          22,
                          0x00, 0x00, 0x00};
    auto park = read_first_int(gr, sizeof(gr), Prefix::STAMP, 1);
    CHECK(park.has_value() && *park == 22);
    CHECK(!read_first_int(gr, sizeof(gr), Prefix::HEADER, 1).has_value());
    auto wrong = read_first_int(gr, sizeof(gr), Prefix::NONE, 1);
    CHECK(wrong.has_value() && *wrong == 0x10);

    const uint8_t gr4[] = {0x00, 0x01, 0x00, 0x00,
                           0, 0, 0, 0,  0, 0, 0, 0,
                           0x07, 0x00, 0x00, 0x00};
    auto v32 = read_first_int(gr4, sizeof(gr4), Prefix::STAMP, 4);
    CHECK(v32.has_value() && *v32 == 7);

    Prefix pf;
    CHECK(parse_prefix("none", pf) && pf == Prefix::NONE);
    CHECK(parse_prefix("stamp", pf) && pf == Prefix::STAMP);
    CHECK(parse_prefix("header", pf) && pf == Prefix::HEADER);
    CHECK(!parse_prefix("Header", pf));
}

int main()
{
    test_cdr();
    test_graph_only_healthy();
    test_graph_faults();
    test_duplicate();
    test_duplicate_with_diag();
    test_graph_before_diag();
    test_diag_stale();
    test_diag_error();
    test_diag_error_level_warn();
    test_diag_stale_over_error();
    test_reset_clears_diag();
    test_join_faults();
    test_ladder_flow();
    test_ladder_recovers_between();
    test_ladder_empty();
    test_ladder_per_fault_hold();
    test_ladder_defer();
    test_common_cause();
    test_common_cause_by_domain();
    test_parse_step();
    test_cdr_first_int();

    if (failures == 0) {
        std::printf("ALL PASSED\n");
        return 0;
    }
    std::printf("%d FAILED\n", failures);
    return 1;
}
