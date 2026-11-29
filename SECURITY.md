# Security Policy

## Supported Versions

Security updates are applied to the latest release and the `main` branch:

| Version | Supported |
|---|---|
| `v1.0.x` / `main` | Yes |
| Older pre-release commits | No |

---

## Reporting a Vulnerability

If you discover a security vulnerability in **SyntraQ**, please **do not** report it through a public GitHub issue.

Instead, please report it privately using **GitHub Security Advisories**:

- Go to **[github.com/vk22006/syntraq/security/advisories/new](https://github.com/vk22006/syntraq/security/advisories/new)** and submit a private report.

To help us investigate quickly, please include:

- A clear description of the issue and where it occurs (file, function, or CLI/Python component).
- Steps to reproduce or a minimal proof-of-concept.
- The version, tag, or commit hash you tested against.
- Potential impact (e.g., memory corruption, crash on malformed input, arbitrary file write).

We will acknowledge your report as soon as possible and work with you to understand, validate, and address valid issues before public disclosure.

---

## Scope & Safety Notes

- **Offline Simulation Only:** SyntraQ is a local C++20/Python research and simulation platform. It does not run a network service, collect telemetry, or interface with physical traffic-signal hardware, and it must **not** be deployed to real-world traffic infrastructure.
- **Relevant Attack Surface:** Security-sensitive areas primarily involve memory safety in C++ (`syntraq_core`, `syntraq_env_capi`), handling untrusted local inputs (CLI flags, configuration/CSV files, or `.onnx` model files loaded via ONNX Runtime), and Python dependencies used for offline training and analysis.
