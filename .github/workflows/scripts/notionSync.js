/**
 * @file notionSync.js
 * Sync perseus-v3 pull requests to the QUT ROAR Notion workspace.
 * Run by .github/workflows/notion-pr-sync.yml.
 *
 * Branches (other PRs are ignored):
 *   feat/*       -> test/<team>  Feature PR
 *   test/<team>  -> main         Merge to main PR
 */

const CONFIG = {
  // Notion database IDs (not secret)
  prDatabase: "42751c0d-3ce2-8114-8498-f37504ad7608",
  tasksDatabase: "42451c0d-3ce2-815d-b2ba-ee9ecf4ad4ca",
  resultsDatabase: "42451c0d-3ce2-81c7-9a8a-f5029d6b870f",

  mainBranch: "main",
  testBranchPrefix: "test/",

  // Fallback teams per test branch, used when a PR has no linked task
  teams: {
    "test/core": ["Software", "Networking", "Electrical"],
    "test/post-landing": ["Post Landing"],
    "test/space-resources": ["Space Resources"],
    "test/site-prep": ["Site Preparation"],
    "test/autonomy": ["Excavation & Autonomy"],
  },

  taskIdPrefix: "ROAR-ACT",
  taskIdProperty: "Task ID",
  taskRelation: "Task",

  taskStatus: {
    ready: "Ready to Test",
    complete: "Complete",
    // Statuses that can be moved to Ready to Test
    canMoveToReady: ["Backlog", "To Do", "In Progress", "Blocked"],
  },
};

const NOTION_VERSION = "2022-06-28";
const NOTION_TEXT_LIMIT = 2000;       // Max characters in a Notion text value
const PAGE_SIZE = 100;                // Max results per Notion query
const MAX_ATTEMPTS = 5;
const RETRY_DELAY_MS = 1000;          // Multiplied by attempt number
const REQUEST_DELAY_MS = 350;         // Stay under Notion's 3 requests per second
const PENDING_RESULT_DELAY_MS = 5000; // Give Notion's automation time to create the row first
const SHORT_SHA_LENGTH = 7;

const KIND = { FEATURE: "Feature", MAIN: "Merge to main" };

const STAGE = {
  IN_REVIEW: "In review",
  AWAITING: "Awaiting test day",
  VALIDATED: "Validated",         // Manual, set after successful test day
  FAILED: "Failed",               // Manual, set after failed test attempt
  DROPPED: "Dropped",             // Manual, for reverted PRs
  ON_MAIN: "On main",
  NOT_MERGED: "Not merged",
};

// Merged into a test branch, not yet on main
const PENDING_STAGES = [STAGE.AWAITING, STAGE.VALIDATED, STAGE.FAILED, STAGE.DROPPED];

const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

// ---------- Notion client ----------

/**
 * Create a Notion API client.
 * @param {string} token Notion integration token
 * @param {Function} fetchImpl fetch implementation, for testing
 * @returns {{call: Function, queryAll: Function}}
 */
function makeNotion(token, fetchImpl = fetch) {
  const headers = {
    Authorization: `Bearer ${token}`,
    "Notion-Version": NOTION_VERSION,
    "Content-Type": "application/json",
  };

  /** Send a request, retry on rate limit or server error. */
  async function call(path, method = "GET", body = null, attempt = 1) {
    const res = await fetchImpl(`https://api.notion.com/v1${path}`, {
      ...(body ? { body: JSON.stringify(body) } : {}),
      method,
      headers,
    });
    const isRetryable = res.status === 429 || res.status >= 500;
    if (isRetryable && attempt < MAX_ATTEMPTS) {
      await sleep(RETRY_DELAY_MS * attempt);
      return call(path, method, body, attempt + 1);
    }
    const json = await res.json();
    if (!res.ok) throw new Error(`Notion ${res.status} on ${method} ${path}: ${json.message}`);
    return json;
  }

  /** Query every page of a database. */
  async function queryAll(databaseId, filter, cursor = null) {
    const page = await call(`/databases/${databaseId}/query`, "POST", {
      ...(cursor ? { start_cursor: cursor } : {}),
      filter,
      page_size: PAGE_SIZE,
    });
    if (!page.has_more) return page.results;
    return [...page.results, ...(await queryAll(databaseId, filter, page.next_cursor))];
  }

  return { call, queryAll };
}

// ---------- Helpers ----------

// Notion property values
const text = (value) => ({
  rich_text: value ? [{ text: { content: String(value).slice(0, NOTION_TEXT_LIMIT) } }] : [],
});
const title = (value) => ({ title: [{ text: { content: String(value ?? "").slice(0, NOTION_TEXT_LIMIT) } }] });
const date = (value) => ({ date: value ? { start: value } : null });
const select = (value) => ({ select: value ? { name: value } : null });
const multiSelect = (values) => ({ multi_select: (values ?? []).map((name) => ({ name })) });

/** Get plain text from a Notion title or text property. */
const plainText = (prop) =>
  (prop?.rich_text ?? prop?.title ?? []).map((part) => part.plain_text ?? part.text?.content ?? "").join("");

/** Get a task's ID for logging, e.g. ROAR-ACT-12. */
function taskLabel(task) {
  const id = task?.properties?.[CONFIG.taskIdProperty]?.unique_id;
  return id ? `${id.prefix ?? CONFIG.taskIdPrefix}-${id.number}` : "task";
}

const getPage = (notion, id) => notion.call(`/pages/${id}`);
const taskStatus = (task) => task?.properties?.Status?.status?.name ?? null;
const relationIds = (row) => (row?.properties?.[CONFIG.taskRelation]?.relation ?? []).map((rel) => rel.id);

/**
 * Get a PR's kind and test branch.
 * @returns {{kind: string, testBranch: string} | null} null if the PR isn't synced
 */
function classify(pr) {
  const base = pr.base?.ref ?? "";
  const head = pr.head?.ref ?? "";
  if (base.startsWith(CONFIG.testBranchPrefix) && head !== CONFIG.mainBranch) {
    return { kind: KIND.FEATURE, testBranch: base };
  }
  if (base === CONFIG.mainBranch && head.startsWith(CONFIG.testBranchPrefix)) {
    return { kind: KIND.MAIN, testBranch: head };
  }
  return null;
}

/** Get the PR State value from GitHub state. */
function stateOf(pr) {
  if (pr.merged_at) return "Merged";
  if (pr.state === "closed") return "Closed";
  if (pr.draft) return "Draft";
  return "Open";
}

/**
 * Get a feature PR's stage from GitHub state, keeping manual stages.
 * @param {object} pr GitHub PR
 * @param {string|null} current Current stage in Notion
 * @param {{backfillMergedStage?: string}} options Stage for merged PRs during backfill
 * @returns {string}
 */
function nextFeatureStage(pr, current, { backfillMergedStage = null } = {}) {
  if (pr.merged_at) {
    const isUnmerged = !current || current === STAGE.IN_REVIEW || current === STAGE.NOT_MERGED;
    return isUnmerged ? (backfillMergedStage ?? STAGE.AWAITING) : current;
  }
  if (pr.state === "closed") {
    return !current || current === STAGE.IN_REVIEW ? STAGE.NOT_MERGED : current;
  }
  return !current || current === STAGE.NOT_MERGED ? STAGE.IN_REVIEW : current;
}

/**
 * Get task numbers from text, e.g. ROAR-ACT-12, roar-act_12, ROAR-ACT 12.
 * @param {...string} strings Text to search
 * @returns {Array<number>} Unique task numbers
 */
function taskNumbers(...strings) {
  const prefix = CONFIG.taskIdPrefix.replace(/[-/\\^$*+?.()|[\]{}]/g, "\\$&");
  const pattern = new RegExp(`${prefix}[-_ ]?(\\d+)`, "gi");
  const haystack = strings.filter(Boolean).join(" ");
  return [...new Set([...haystack.matchAll(pattern)].map((match) => Number(match[1])))];
}

/** Get task page IDs from task numbers. */
async function findTasks(notion, numbers, core) {
  const ids = [];
  for (const number of numbers) {
    const label = `${CONFIG.taskIdPrefix}-${number}`;
    try {
      const res = await notion.call(`/databases/${CONFIG.tasksDatabase}/query`, "POST", {
        filter: { property: CONFIG.taskIdProperty, unique_id: { equals: number } },
        page_size: 1,
      });
      if (res.results.length) ids.push(res.results[0].id);
      else core.warning(`No Task found for ${label}`);
    } catch (err) {
      core.warning(`Could not look up ${label}: ${err.message}`);
    }
  }
  return ids;
}

/** Get teams from linked tasks. */
async function taskTeams(notion, taskIds, core) {
  const teams = new Set();
  for (const id of taskIds) {
    try {
      const team = (await getPage(notion, id))?.properties?.Team?.select?.name;
      if (team) teams.add(team);
    } catch (err) {
      core.warning(`Could not read team for task ${id}: ${err.message}`);
    }
  }
  return [...teams];
}

/** Get the Pull Requests row for a PR number. */
async function findPrRow(notion, number) {
  const res = await notion.call(`/databases/${CONFIG.prDatabase}/query`, "POST", {
    filter: { property: "PR #", number: { equals: number } },
    page_size: 1,
  });
  return res.results[0] ?? null;
}

// ---------- PR sync ----------

/** Build Notion properties from GitHub PR data. */
function prProperties(pr, kind) {
  const isMerged = Boolean(pr.merged_at);
  return {
    Title: title(pr.title),
    "PR #": { number: pr.number },
    Link: { url: pr.html_url },
    State: select(stateOf(pr)),
    Kind: select(kind.kind),
    "Test Branch": select(kind.testBranch),
    Author: text(pr.user?.login),
    Branch: text(pr.head?.ref),
    Created: date(pr.created_at),
    Updated: date(pr.updated_at),
    Merged: date(pr.merged_at),
    "Merge Commit": text(isMerged && pr.merge_commit_sha ? pr.merge_commit_sha.slice(0, SHORT_SHA_LENGTH) : ""),
  };
}

/**
 * Create or update a PR's Notion row, then apply merge effects.
 * @param {object} args
 * @param {object} args.notion Notion client
 * @param {object} args.pr GitHub PR
 * @param {object} args.core GitHub Actions core
 * @param {string} [args.backfillMergedStage] Stage for merged PRs during backfill
 * @param {boolean} [args.shouldSkipMergeEffects] Don't change tasks (backfill)
 * @returns {Promise<object|null>} PR kind, or null if not synced
 */
async function syncPr({ notion, pr, core, backfillMergedStage = null, shouldSkipMergeEffects = false }) {
  const kind = classify(pr);
  if (!kind) {
    core.info(`Skipping PR #${pr.number} (${pr.head?.ref} -> ${pr.base?.ref}): not a test-branch PR`);
    return null;
  }

  const existing = await findPrRow(notion, pr.number);
  const properties = prProperties(pr, kind);

  let stage = null;
  if (kind.kind === KIND.FEATURE) {
    const currentStage = existing?.properties?.Stage?.select?.name ?? null;
    stage = nextFeatureStage(pr, currentStage, { backfillMergedStage });
    properties.Stage = select(stage);
  }

  // Link tasks from title and branch, keep manual links
  const found = await findTasks(notion, taskNumbers(pr.title, pr.head?.ref), core);
  const taskIds = [...new Set([...relationIds(existing), ...found])];
  if (found.length) properties[CONFIG.taskRelation] = { relation: taskIds.map((id) => ({ id })) };

  // Get teams from linked tasks, fall back to branch teams if unset
  const teams = await taskTeams(notion, taskIds, core);
  if (teams.length) properties.Team = multiSelect(teams);
  else if (!existing?.properties?.Team?.multi_select?.length) properties.Team = multiSelect(CONFIG.teams[kind.testBranch]);

  if (existing) await notion.call(`/pages/${existing.id}`, "PATCH", { properties });
  else await notion.call("/pages", "POST", { parent: { database_id: CONFIG.prDatabase }, properties });
  core.info(`${existing ? "Updated" : "Created"} ${kind.kind} PR #${pr.number} [${stage ?? "-"}]: ${pr.title}`);

  if (!shouldSkipMergeEffects) await applyMergeEffects({ notion, pr, kind, stage, taskIds, core });
  return kind;
}

/** Move tasks to Ready to Test on feature merge, or mark features On main on main merge. */
async function applyMergeEffects({ notion, pr, kind, stage, taskIds, core }) {
  if (!pr.merged_at) return;
  if (kind.kind === KIND.FEATURE && stage === STAGE.AWAITING) {
    if (!taskIds.length) {
      core.warning(`PR #${pr.number} merged into ${kind.testBranch} with no ${CONFIG.taskIdPrefix} task linked.`);
    }
    await markTasksReady({ notion, taskIds, core });
  }
  if (kind.kind === KIND.MAIN) await completeMainMerge({ notion, testBranch: kind.testBranch, core });
}

/** Move linked tasks to Ready to Test. */
async function markTasksReady({ notion, taskIds, core }) {
  for (const id of taskIds) {
    try {
      const task = await getPage(notion, id);
      const status = taskStatus(task);
      if (CONFIG.taskStatus.canMoveToReady.includes(status)) {
        await notion.call(`/pages/${id}`, "PATCH", {
          properties: { Status: { status: { name: CONFIG.taskStatus.ready } } },
        });
        core.info(`${taskLabel(task)}: ${status} -> ${CONFIG.taskStatus.ready}`);
        await ensurePendingResult({ notion, task, core });
      } else {
        core.info(`${taskLabel(task)} left at ${status}`);
      }
    } catch (err) {
      core.warning(`Could not update task ${id}: ${err.message}`);
    }
    await sleep(REQUEST_DELAY_MS);
  }
}

/**
 * Create a waiting Test Results row (no Test Day, Result "Not run") if missing.
 * @returns {Promise<object>} Existing or new row
 */
async function ensurePendingResult({ notion, task, core, waitMs = PENDING_RESULT_DELAY_MS }) {
  await sleep(waitMs);
  const existing = await notion.call(`/databases/${CONFIG.resultsDatabase}/query`, "POST", {
    filter: {
      and: [
        { property: "Task", relation: { contains: task.id } },
        { property: "Test Day", relation: { is_empty: true } },
        { property: "Result", select: { equals: "Not run" } },
      ],
    },
    page_size: 1,
  });
  if (existing.results.length) return existing.results[0];

  const row = await notion.call("/pages", "POST", {
    parent: { database_id: CONFIG.resultsDatabase },
    properties: {
      Name: title(plainText(task.properties?.Name) || taskLabel(task)),
      Task: { relation: [{ id: task.id }] },
      Result: select("Not run"),
    },
  });
  core.info(`${taskLabel(task)}: added to Awaiting a Test Day`);
  return row;
}

// ---------- Merges to main ----------

/** Get feature PRs merged into a test branch but not yet on main. */
function pendingFeatures(notion, testBranch) {
  return notion.queryAll(CONFIG.prDatabase, {
    and: [
      { property: "Kind", select: { equals: KIND.FEATURE } },
      { property: "Test Branch", select: { equals: testBranch } },
      { or: PENDING_STAGES.map((stage) => ({ property: "Stage", select: { equals: stage } })) },
    ],
  });
}

/** Get the reason a feature PR is blocked from main, or null if clear. */
async function blockReason(notion, row) {
  const stage = row.properties?.Stage?.select?.name ?? null;
  if (stage === STAGE.DROPPED) return null;
  if (stage === STAGE.FAILED) return "marked Failed on the PR";

  const taskIds = relationIds(row);
  if (!taskIds.length) {
    if (stage === STAGE.VALIDATED) return null;
    return `no ${CONFIG.taskIdPrefix} task linked (link one, or set Stage to Validated)`;
  }

  const notDone = [];
  for (const id of taskIds) {
    const task = await getPage(notion, id);
    const status = taskStatus(task);
    if (status !== CONFIG.taskStatus.complete) notDone.push(`${taskLabel(task)} is ${status ?? "unset"}`);
  }
  return notDone.length ? notDone.join(", ") : null;
}

/**
 * Mark cleared features On main after a test branch merges into main.
 * @param {object} args
 * @param {object} args.notion Notion client
 * @param {string} args.testBranch Test branch that was merged
 * @param {object} args.core GitHub Actions core
 */
async function completeMainMerge({ notion, testBranch, core }) {
  const rows = await pendingFeatures(notion, testBranch);
  let movedCount = 0;
  for (const row of rows) {
    const reason = await blockReason(notion, row);
    if (reason) {
      core.warning(`#${row.properties["PR #"]?.number} reached main without passing a test day: ${reason}`);
      continue;
    }
    if (row.properties?.Stage?.select?.name !== STAGE.DROPPED) {
      await notion.call(`/pages/${row.id}`, "PATCH", { properties: { Stage: select(STAGE.ON_MAIN) } });
      movedCount += 1;
    }
    await sleep(REQUEST_DELAY_MS);
  }
  core.info(`Merge of ${testBranch} into main: ${movedCount} feature(s) moved to "${STAGE.ON_MAIN}"`);
}

/**
 * Ready for main check. Fail if any feature on the test branch is blocked.
 * @param {object} args
 * @param {object} args.notion Notion client
 * @param {object} args.pr GitHub PR (test/* -> main)
 * @param {object} args.core GitHub Actions core
 * @returns {Promise<{isReady: boolean, blockers: Array<object>}>}
 */
async function readyForMain({ notion, pr, core }) {
  const kind = classify(pr);
  if (kind?.kind !== KIND.MAIN) {
    core.info("Not a test/* -> main PR, check not applicable.");
    return { isReady: true, blockers: [] };
  }

  const rows = await pendingFeatures(notion, kind.testBranch);
  const blockers = [];
  for (const row of rows) {
    const reason = await blockReason(notion, row);
    if (reason) blockers.push({ row, reason });
  }

  const lines = blockers.map(({ row, reason }) => `- #${row.properties["PR #"]?.number} ${plainText(row.properties.Title)}: ${reason}`);
  const summary = blockers.length
    ? `Not ready. These features on ${kind.testBranch} haven't passed a test day:\n\n${lines.join("\n")}\n\nMark their tasks Complete in Notion once they pass, then re-run this check.`
    : `All ${rows.length} feature(s) on ${kind.testBranch} have passed. Clear to merge.`;
  await core.summary.addHeading(`Ready for main: ${kind.testBranch} -> ${CONFIG.mainBranch}`, 3).addRaw(summary).write();

  if (blockers.length) {
    core.setFailed(`${blockers.length} feature(s) on ${kind.testBranch} haven't passed a test day.`);
    return { isReady: false, blockers };
  }
  core.info(`All features on ${kind.testBranch} have passed.`);
  return { isReady: true, blockers: [] };
}

// ---------- Backfill ----------

/**
 * Sync existing PRs, oldest first. Records history only, doesn't change tasks.
 * @param {object} args
 * @param {object} args.notion Notion client
 * @param {Array<object>} args.prs GitHub PRs
 * @param {object} args.core GitHub Actions core
 * @param {string} args.mergedStage Stage for already merged feature PRs
 */
async function backfill({ notion, prs, core, mergedStage }) {
  const relevant = prs.filter((pr) => classify(pr)).sort((a, b) => a.number - b.number);
  core.info(`Backfilling ${relevant.length} of ${prs.length} PRs`);
  for (const pr of relevant) {
    await syncPr({ notion, pr, core, backfillMergedStage: mergedStage, shouldSkipMergeEffects: true });
    await sleep(REQUEST_DELAY_MS);
  }
}

module.exports = {
  CONFIG,
  STAGE,
  KIND,
  makeNotion,
  classify,
  nextFeatureStage,
  taskNumbers,
  syncPr,
  readyForMain,
  completeMainMerge,
  ensurePendingResult,
  backfill,
};
