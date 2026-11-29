# Contributing to SyntraQ

First off, thank you for considering contributing to **SyntraQ**! Whether you are fixing a typo, reporting a simulation quirk, improving the UI, adding tests, or experimenting with a new signal controller or routing heuristic, **we welcome all kinds of contributions**.

You don't need to be a C++20 or reinforcement learning expert to help out. Every improvement—big or small—makes the project better for everyone.

---

## Ways You Can Contribute

- **Report bugs & edge cases:** Found a crash, an unexpected deadlock in a grid scenario, or a broken link in the docs? Open an [issue](https://github.com/vk22006/syntraq/issues) with steps to reproduce.
- **Improve documentation & translations:** Clarify explanations, add examples, or help keep our localized READMEs (`docs/README_*.md`) accurate and natural.
- **Enhance the simulation & AI:** Work on signal controllers (`src/signals/`), routing algorithms (`src/routing/`), microscopic vehicle physics (`src/vehicles/`), or Python ML/RL pipelines.
- **UI & developer experience:** Improve the Raylib / Dear ImGui visualization, debug overlays, CLI ergonomics, or build scripts.
- **Tests & benchmarks:** Add unit tests in `tests/` or share reproducible benchmark findings.

---

## Getting Started Locally

### 1. Fork & Clone

```bash
git clone https://github.com/<your-username>/syntraq.git
cd syntraq
```

### 2. Build and Run Tests

SyntraQ uses **C++20**, **CMake (≥ 3.25)**, and **Ninja**:

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure
```

To run the simulator after building:

```bash
./build/bin/syntraq          # Linux / macOS
.\build\bin\syntraq.exe      # Windows
```

For headless benchmarks or quick verification:

```bash
./build/bin/syntraq --headless --duration 60 --seed 42
```

> **Note:** Our CI builds with `-Wall -Wextra -Wpedantic -Werror` across Linux, Windows (`x64`, `x86`, `ARM64`), and macOS (`AppleClang`). Please keep your C++ changes warning-free (for example, mark overridden virtual methods with `override` and avoid unused variables).

---

## Making Changes & Opening a Pull Request

1. **Create a branch** from `main` with a clear name (e.g., `fix/adaptive-phase-timer` or `docs/clarify-mdp-state`).
2. **Keep PRs focused** on one logical change so they are easy to review.
3. **Add or update tests** in `tests/` if you are changing simulation behavior, controllers, routing, or metrics.
4. **Verify everything builds and passes** locally with `ctest --test-dir build --output-on-failure`.
5. **Open a Pull Request** against `main` describing *what* changed and *why*. If your change affects the GUI or overlays, a quick screenshot or GIF is always appreciated!

If you are thinking about a larger feature or architectural change, feel free to open an issue first to chat about the approach before writing a lot of code.

---

## Community & Conduct

Please be kind, respectful, and constructive in issues, pull requests, and discussions. We are all here to learn, build, and improve traffic simulation research together.

By contributing, you agree that your contributions will be licensed under the project's **MIT License** ([LICENSE](LICENSE)).
