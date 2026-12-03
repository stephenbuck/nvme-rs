# Third-party skills

`domain-embedded/` and `unsafe-checker/` come from https://github.com/actionbook/rust-skills at commit
5c40d3ad785193231b7d0dbfb8e1eb447e5edd94 (MIT, as declared in that repository's `.claude-plugin/plugin.json`; the repository has no LICENSE file).  Only these two skills were taken: not the
plugin's prompt hook, MCP server, commands or agents.

Local changes: the ASCII-art banner was removed from `unsafe-checker/SKILL.md`; `domain-embedded/SKILL.md` has a note on this
crate's use of `alloc` and no `user-invocable: false` (so `/domain-embedded` works).

`rust-best-practices/` (with its `references/`), `rust-review/` and `rust-port/` come from https://github.com/morganlinton/BeautifulRust
at commit b9718436d77ee7bcf17cdcb6aa27628feb95d97a (MIT, see LICENSE.beautifulrust).  Taken unchanged, without the plugin's remote MCP
server (`mcp.beautifulrust.dev`), its clippy config and lint checker, and the skills' eval fixtures.
