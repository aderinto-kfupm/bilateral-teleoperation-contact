#!/bin/sh
# Publish the web app: update the branch web-studies-deploy (what Coolify builds) from the last commit, with ONLY the
# files the site needs, and push it. The repository is public: the paper, report and slides never go into this branch.
#   sh phase4-package/web-studies/publish.sh
# Your working tree, index and current branch are not touched.
set -eu
cd "$(git rev-parse --show-toplevel)"
branch=web-studies-deploy
tab=$(printf '\t')
keep="docker-compose\.coolify\.yml|phase4-package/(\.dockerignore|web-studies/.*|src/bteleop/src/.*\.py|user-studies/(study[1-4]_[a-z_]+|study_common)\.py|shared/figures/(surface_[a-z]+|kfupm_logo)\.png)"
export GIT_INDEX_FILE="$(git rev-parse --absolute-git-dir)/publish.index"
trap 'rm -f "$GIT_INDEX_FILE"' EXIT
git read-tree --empty
git ls-tree -r HEAD | grep -E "$tab($keep)\$" | git update-index --index-info
tree=$(git write-tree)
parent=$(git rev-parse -q --verify "refs/heads/$branch" || true)
if [ -n "$parent" ] && [ "$(git rev-parse "$parent^{tree}")" = "$tree" ]; then
    echo "nothing new in the last commit"
else
    commit=$(git commit-tree "$tree" ${parent:+-p "$parent"} -m "web-studies from $(git rev-parse --short HEAD)")
    git update-ref "refs/heads/$branch" "$commit"
fi
git push origin "$branch"
