# GitterCraft updates

## Reviewing SolidCraft

The daily workflow on main compares SolidCraft main with the published GitterCraft development branch. It records the exact two commits, their common ancestor and the latest stable SolidCraft tag. It checks a temporary combined tree without pushing a branch, advancing an existing pull request or installing anything. A separate job with issue access maintains one review issue. Review the linked comparison and test logs before deciding whether to integrate anything.

A passing run covers published files only. Include local edits and untracked project sources in a private snapshot and repeat the integration checks in a separate worktree before approval. A previous draft such as PR #2 remains pinned to its own head. Never treat it as the daily candidate without comparing the commit IDs.

## Desktop releases

The default desktop channel is [GitterCraft Releases](https://github.com/ahmetserdarguldibi/GitterCraft/releases). A release build uses the existing SOLIDCRAFT_VERSION build variable and a stable semantic version tag such as v1.2.3. Development builds retain the existing update opt-out. An administrator-specified HTTPS feed still takes precedence.

For Windows x64, publish gittercraft-windows-x64.msi or gittercraft-windows-x64-portable.zip and SHA256SUMS.txt with matching filenames. A standalone GitterCraft-1.2.3-windows-x64.exe is also supported. Keep the executable and companion CLI names consistent inside portable packages. Legacy solidcraft-* asset names are accepted from the GitterCraft repository for compatibility with the inherited packaging workflow. Builds configured for signature verification also require the corresponding checksum signature.

Upstream release notifications never publish a desktop release. Until the first stable release exists, a manual check reports that GitHub could not find one.
