# Contributing to NeuroStun

Thank you for your interest in improving NeuroStun. Contributions from individuals
and companies are welcome. Commercial use does not require contributing changes
back to the project.

## Proposing changes

- Use GitHub Issues to report non-security bugs or propose enhancements.
- Discuss substantial changes before opening a pull request.
- Keep changes focused and explain their purpose and expected behaviour.
- Update relevant documentation and include tests where applicable.
- Document new or changed dependencies, their versions, licenses and any
  additional redistribution requirements.
- Avoid committing local environments, credentials, device-specific identifiers,
  confidential calibration data, proprietary binaries, model weights or datasets
  unless expressly approved and appropriately licensed.

## Testing and industrial safety

Prefer simulation, offline tests and mock hardware. Do not test contributions
on physical equipment without an authorised, risk-assessed test environment.
Describe the tests performed and any limitations, including when hardware tests
were not performed. Changes to motion, perception, control or safety-related
behaviour should clearly document their implications.

NeuroStun is a research prototype and is not supplied as a certified industrial
safety system. See [README.md](README.md) for the applicable safety disclosures.

## Licensing and attribution

Unless explicitly stated otherwise, contributions intentionally submitted for
inclusion in NeuroStun are subject to Apache-2.0 in accordance with Section 5 of
the [Apache License 2.0](LICENSE).

Contributors must have the necessary rights to submit their contributions,
including any required employer or third-party authorisation. Identify any
third-party material and its origin, license and modifications. Preserve
applicable copyright, license and attribution notices, and update `NOTICE`,
`REUSE.toml` and the third-party license inventory where appropriate.

Do not submit proprietary or confidential material without the necessary rights
and authorisation. Contributions are reviewed before acceptance; submission does
not guarantee inclusion.

## Security issues

Report suspected security vulnerabilities privately as described in
[SECURITY.md](SECURITY.md), rather than through public issues or pull requests.
