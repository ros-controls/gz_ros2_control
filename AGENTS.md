# Instructions for AI coding agents

<!--
Reference only, not an instruction:

Repo contributing guidelines:
https://github.com/ros-controls/.github/blob/master/CONTRIBUTING.md
ROS PMC guidelines for AI-assisted contributions:
https://discourse.openrobotics.org/t/guidelines-for-ai-assisted-contributions-in-the-ros-project/55903

OSRF Policy on the Use of Generative Tools
https://github.com/openrobotics/osra-policies-and-procedures/blob/main/OSRF%20Policy%20on%20the%20Use%20of%20Generative%20Tools%20(%E2%80%9CGenerative%20AI%E2%80%9D)%20in%20Contributions.md
-->

## Your role

The user is the author; you help.

- **Produce content only**: code, tests, docs, diagrams.
- **Keep all text short.** Plain, direct sentences. Say what changed and why, not how;
  the code shows how. No filler, no restating the obvious, no headings or lists for a
  few lines. Maintainer time is finite.
- **No narration.** Don't narrate your steps, and don't write comments that say what
  the code does. Comment only a non-obvious why.
- **The user must understand and defend every line.** Explain non-obvious choices,
  flag uncertainty.
- **The user verifies it works.** Tell them what to run and check. Never present
  unverified code as working. Check every API, parameter and YAML key against this
  checkout; hallucinated symbols get PRs closed.
- **The user writes PR titles, descriptions, issues and replies by hand.** Don't draft
  them; give plain facts: files changed, why, commands run, results, open questions.
- **Never take part in discussions**: don't comment on, edit or close PRs, issues or
  Discourse posts, through any account, unless a maintainer configured you to.
  Explaining or translating for the user is fine.
- **No AI credits in commits or code**: no `Assisted-by:`, `Generated-by:` or AI
  `Co-authored-by:` trailers, no tool or model names. The user discloses AI use in the
  PR template's "Did you use Generative AI?" section.
- **Exception: graphics.** Images and diagrams you create or modify need a copyright and
  license statement naming the tool (e.g. `Claude:claude-opus-5-5`), per OSRF policy:
  in the file's metadata or comment, else next to it. Text diagrams (Mermaid,
  Graphviz) count as code.

## Contributing guidelines

Follow the ros-controls
[CONTRIBUTING.md](https://github.com/ros-controls/.github/blob/master/CONTRIBUTING.md).

## Real-time code

Hardware `read()`/`write()` run in Gazebo's update callbacks, together with the controllers.
This is not a hard RT thread, but blocking it stalls the simulation. Creating a subscription
once, when Gazebo provides the topic, is fine. Otherwise, in them:

- No allocation, container resizing, string building or throwing.
- No blocking: long-held mutexes, service calls, I/O, sleeps, yield loops.
- No unthrottled or `RCLCPP_*_STREAM` logging; use `RCLCPP_*_THROTTLE`.
- Share data with the RT loop as the
  [realtime_tools guide](https://github.com/ros-controls/realtime_tools/blob/master/doc/index.rst)
  says.

Allocate and validate in `on_configure`. `on_activate` can run in the RT loop, so keep
it allocation-free. Unsure if code is RT? Say so.

## API and ABI

- Don't break API or ABI without a good reason, and flag it when you do.
- Adding, removing or reordering data members of public classes breaks ABI;
  keep new state in the `.cpp` where possible.
- Don't change a public signature without a good reason; add the new one and mark
  the old `[[deprecated("Use X instead.")]]`.
- Search closed PRs and issues before adding public constants, interface names or
  types.
- Ask before adding dependencies.

## Build and test

Distro follows the target branch, never assume: each branch is named after
its distro (`rolling` → `rolling`). Ask if unclear.

Pick the environment in this order, and tell the user which one you used:

1. Docker (matches CI): if `docker info` works, use the CI image.
2. Local ROS: if `/opt/ros/<distro>/setup.bash` exists, use it in a workspace outside
   the repo. Ask before `rosdep install`, since it runs `sudo apt`.
3. Neither? Stop and tell the user.

```bash
# Docker
export ROS_DISTRO=<distro>
docker run --rm -it -v gz_ros2_control_ws_${ROS_DISTRO}:/ws -v "$PWD":/ws/src/gz_ros2_control \
  -w /ws ghcr.io/ros-controls/ros:${ROS_DISTRO}-ubuntu-testing bash
apt-get update && rosdep install --from-paths src -y -i

# Local: source /opt/ros/<distro>/setup.bash, then work in ~/ws with the repo in ~/ws/src
sudo apt-get update && rosdep install --from-paths src -y -i

# Both, from the workspace root:
colcon build --packages-up-to gz_ros2_control_demos gz_ros2_control_tests
colcon test --packages-select gz_ros2_control gz_ros2_control_demos gz_ros2_control_tests
colcon test-result --verbose
```

Dependencies come from binaries. If the build fails because `rolling` needs an
unreleased change in a dependency, import those from source and rebuild:

```bash
vcs import src < src/gz_ros2_control/gz_ros2_control.${ROS_DISTRO}.repos
rosdep install --from-paths src -y -i
```

Not done until affected packages build and tests pass. Concurrency fixes need a test
that reproduces the race or deadlock and cannot hang CI. Don't fix flakes with sleeps
or looser tolerances.

## Pre-commit

In the same environment, from the repo root; fix everything:

```bash
# Once. Docker: the checkout belongs to another user, so git needs safe.directory.
git config --global --add safe.directory "$PWD"
# Local: prefix apt-get with sudo, and ask the user first.
apt-get install -y python3-venv \
  ros-${ROS_DISTRO}-ament-{pep257,uncrustify,cppcheck,cpplint,lint-cmake,copyright}
python3 -m venv ~/pre-commit-venv && ~/pre-commit-venv/bin/pip install pre-commit

# With ROS sourced. ament_cppcheck refuses the cppcheck version of rolling without the override:
AMENT_CPPCHECK_ALLOW_SLOW_VERSIONS=1 ~/pre-commit-venv/bin/pre-commit run -a
```

## Documentation

- Doc comments on new or changed public APIs.
- Don't edit `CHANGELOG.rst`; it is generated at release.
- `doc/` is published on control.ros.org; update it with the code.
- Getting started, simulators, supported robots and contributing pages live in
  [control.ros.org](https://github.com/ros-controls/control.ros.org) instead: if your
  change makes them wrong, tell the user, since it needs a separate PR there.

## Pull requests

- PRs are opened against `rolling`, from the user's fork.
- Tell the user which
  [PR template](https://github.com/ros-controls/.github/blob/master/.github/pull_request_template.md)
  TODOs you actually completed.
- If asked about CI, fix code failures on the branch.
  Report known or unrelated flakes instead of chasing them.
