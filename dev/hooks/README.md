# Optional changelog hint

To enable the hook in this checkout, run `git config --local core.hooksPath dev/hooks` from the repository root. This changes which hooks Git runs. If you already use custom hooks, call `dev/hooks/commit-msg "$1"` from your existing commit-msg hook instead.

The hook checks the first nonblank, noncomment line and prints a hint if it lacks a recognized prefix. It never edits the message or rejects the commit. Merge, revert and autosquash subjects are skipped.

| Changelog section | Prefixes | Example |
| --- | --- | --- |
| Performance | perf, optimize | optimize chunk loading |
| Added | add, feat | feat(ui): add pack search |
| New Functions | api | api: expose entity queries |
| Changes | change, update | update ECS docs |
| Fixes | fix | fix inventory scrolling |

Prefixes are case insensitive. To return to the default hooks directory after enabling this hook, run `git config --local --unset core.hooksPath`.
