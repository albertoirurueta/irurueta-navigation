# Posting recipes

Post only after the user confirmed the draft (SKILL.md Step 8). Write the body to a temp file and post from the file.

## Per host

- **GitHub**: PR `gh pr comment <pr> --body-file <file>`; issue `gh issue comment <id> --body-file <file>`.
- **Bitbucket**: PR comment through Bitbucket MCP tools (`ToolSearch` "bitbucket") or the REST API
  (`POST .../pullrequests/<id>/comments`).
- **Azure DevOps / TFS**: PR thread through `az repos pr` / Azure DevOps MCP tools, or the REST pull request threads API.
- **Jira**: comment, or attachment plus comment, through a connected Jira MCP tool (search with `ToolSearch` "jira").

## Hosting binaries

1. Native attachments when the host offers them: Jira attachments, Azure DevOps PR/work-item attachments; embed by their URL.
2. Otherwise push the files to an `evidence/<ticket-id>` branch on the same remote (never the PR branch or the base branch),
   after a separate user confirmation naming the branch and files, and link them with commit-SHA raw URLs
   (`https://.../raw/<sha>/<path>`) so links do not change.
3. Fallback when no channel works: post the text evidence only and list the local files (absolute paths) in the report.
