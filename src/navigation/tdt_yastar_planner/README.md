# Experimental T-DT YAstar global-search adapter

Vendor: https://github.com/T-DT-Algorithm-2026/tdt-nav-kit (MIT, license in vendor/LICENCE). The adapter maps a Nav2 costmap snapshot to YAstar and returns a Nav2 Path. Unknown and inscribed/lethal cells are blocked. Diagonal corner cutting is rejected. The plugin is not selected by default.

This is only the open-source search component. It does not implement T-DT trajectory optimization, a local map, recovery or controller. The existing MINCO controller relies on `/opt_path`, so choosing this plugin alone is not a complete navigation replacement; a compatible controller or trajectory adapter and end-to-end verification are needed.

Source archive: `tdt-nav-kit` main downloaded 2026-12-10, archive SHA-256 `0027c98ffcaa2647eadbe266c558e1b2a47ba88820bcc2924e6c4b445903771a`. The remote main branch was observed at `b85e90df6dda5dba9345fde92122e0e5337b8b24`; the archive was not independently verified against that commit. The vendored implementation adds the missing `<iostream>` include for standalone compilation.

Verified: isolated single-worker compilation and a small open-door/closed-wall search test. Nav2 plugin activation, footprint geometry, dynamic obstacles, optimizer/control bridging and simulation comparisons are not yet verified. This experimental plugin rejects diagonal corner cutting and blocks unknown cells; it must not be treated as a validated replacement.
