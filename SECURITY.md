# Security policy

Report security or privacy vulnerabilities privately using GitHub's **Security → Report a vulnerability** feature if enabled. If unavailable, open an issue containing only a request for a private reporting channel; do not disclose the vulnerability, credentials, location or exploit details publicly.

## Safe diagnostics

Never upload raw Home Assistant logs, configuration, `.storage`, GPS histories,
PBF extracts, cached tiles, traffic payloads, API keys, tokens, private URLs,
coordinates, tracker/entity names, instance IDs or local filesystem paths.
The built-in diagnostic export uses an allowlist, but review it before sharing.
Use synthetic coordinates, reproducible steps and redacted error descriptions.

If a credential has been exposed, revoke/rotate it immediately. Deleting a
commit does not guarantee removal from caches, forks or clones.

## Supported versions

Security fixes are targeted at the latest published version. Offline tests
do not certify all real-world map completeness, traffic or HA runtime behavior.

The MIT license applies to the project software; OSM map data and TomTom
services remain subject to their respective licenses and terms.
