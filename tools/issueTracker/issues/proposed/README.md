# Proposed issues and resolutions

This folder holds the issues a contributor proposes, one `.json` file each, named by date, author and title
(`exudev issue propose`); `resolutions/` holds the proposed resolutions (`exudev issue propose-resolution`). They have
no issue number, so that the proposals of two branches never collide and no version changes. The maintainer raises
them with `exudev issue add-proposed` or `exudev issue apply-proposed`, which moves each proposal to `../open/` with a
number. The procedure: [docs/dev/WORKFLOW.md](../../../../docs/dev/WORKFLOW.md), *Proposed issues*.

This file keeps the folder from becoming empty: when its last proposal is raised on one branch, git would otherwise
take the folder for renamed to `../open/` and move a proposal added on another branch there when the two are merged.
The tracker reads only the `.json` files.
