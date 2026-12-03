# Security

## Reporting a vulnerability

Please report security problems privately, through this repository's **Security** tab: **Report a vulnerability**. Do not open a public issue for them.

Include what you ran, the input file (or a minimal one that shows the problem) and what happened. You will get a reply as soon as the maintainer can manage; this is a one-person project, so allow a few days.

## What counts

classic2gz reads files from packages its user did not necessarily write, and `migrate --write` edits files on disk. Problems worth reporting include:

- a file that makes classic2gz write, create or delete anything other than the model file and bridge file it names in its report;
- a file that makes classic2gz hang, or use memory far out of proportion to its size;
- a file that makes classic2gz read other files, reach the network, or run code.

For reference, the current design: XML is parsed with entity resolution, DTD loading and network access turned off, and very large trees refused; xacro is read as XML, never evaluated; nothing from an input file is executed; a rewritten file is written to a temporary file next to it and moved into place, so an interrupted run leaves the original intact.

Wrong migration output (a bad mapping, a missed plugin) is a normal bug: please open an issue for it.

## Supported versions

Fixes go into the latest release only.
