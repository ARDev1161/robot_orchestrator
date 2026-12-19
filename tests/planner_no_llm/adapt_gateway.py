"""Patch CI's temporary pinned planner checkout only."""
from pathlib import Path
import sys

path = Path(sys.argv[1])
mode = sys.argv[2]
code = path.read_text()
if mode == "compat":
    before = "std::make_shared<plansys2::ProblemExpertClient>();"
    after = "std::make_shared<plansys2::ProblemExpertClient>(shared_from_this());"
elif mode == "preserve":
    start = code.index("    bool ok = true;")
    end = code.index("    in_flight_ = false;", start)
    before = code[start:end]
    assert "clearGoal()" in before and "setGoal(goal_tree)" in before
    after = """    bool ok = false;
    try {
      const auto goal_tree = parser::pddl::fromString(goal);
      ok = problem_expert_client_->setGoal(goal_tree);
    } catch (const std::exception &ex) {
      RCLCPP_WARN(get_logger(), "Goal parse failed: %s", ex.what());
    }
"""
else:
    raise SystemExit("unknown CI variant")
assert code.count(before) == 1
path.write_text(code.replace(before, after))
