# Security Policy

## Reporting a vulnerability

Please report suspected vulnerabilities privately through the repository's
GitHub Security tab using **Report a vulnerability**, if private vulnerability
reporting is enabled.

If that feature is unavailable, contact the project maintainer using the
company contact listed in the ROS package manifests (`github@toennies-ai.de`)
to request a confidential reporting channel. Do not send sensitive technical
details until an appropriate channel has been established.

Do not disclose sensitive vulnerabilities in public GitHub Issues, pull requests
or discussions before coordinated disclosure.

Please include, where available:

- A description of the vulnerability and its potential impact.
- The affected release, commit, configuration and relevant dependency versions.
- Reproduction steps using simulation, mock hardware or another safe environment.
- Relevant logs or evidence with secrets and personal or confidential data removed.
- Potential cybersecurity or physical safety implications.

## Industrial safety

NeuroStun is a research prototype and is not supplied as a certified industrial
safety system. Security testing must not endanger people, animals, equipment or
production environments. Do not test on systems without authorisation.
Prefer simulation or isolated test environments and avoid physical robot motion
when investigating a vulnerability.

## Supported versions and maintenance

No fixed security support period, response time or service-level agreement is
promised by this policy. Report issues against the affected release or commit,
and indicate whether they also affect the latest available version if known.

The project is provided under the [Apache License 2.0](LICENSE), subject to its
warranty and liability provisions and applicable mandatory law. This policy
does not restrict the rights granted by that license.
