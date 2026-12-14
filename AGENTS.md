# AGENTS.md

Behavioral guidelines to reduce common LLM coding mistakes. Merge with project-specific instructions as needed.

**Tradeoff:** These guidelines bias toward caution over speed. For trivial tasks, use judgment.

## 1. Think Before Coding

**Don't assume. Don't hide confusion. Surface tradeoffs.**

Before implementing:
- State your assumptions explicitly. If uncertain, ask.
- If multiple interpretations exist, present them - don't pick silently.
- If a simpler approach exists, say so. Push back when warranted.
- If something is unclear, stop. Name what's confusing. Ask.

## 2. Simplicity First

**Minimum code that solves the problem. Nothing speculative.**

- No features beyond what was asked.
- No abstractions for single-use code.
- No "flexibility" or "configurability" that wasn't requested.
- No error handling for impossible scenarios.
- If you write 200 lines and it could be 50, rewrite it.

Ask yourself: "Would a senior engineer say this is overcomplicated?" If yes, simplify.

## 3. Surgical Changes

**Touch only what you must. Clean up only your own mess.**

When editing existing code:
- Don't "improve" adjacent code, comments, or formatting.
- Don't refactor things that aren't broken.
- Match existing style, even if you'd do it differently.
- If you notice unrelated dead code, mention it - don't delete it.

When your changes create orphans:
- Remove imports/variables/functions that YOUR changes made unused.
- Don't remove pre-existing dead code unless asked.

The test: Every changed line should trace directly to the user's request.

## 4. Goal-Driven Execution

**Define success criteria. Loop until verified.**

Transform tasks into verifiable goals:
- "Add validation" → "Write tests for invalid inputs, then make them pass"
- "Fix the bug" → "Write a test that reproduces it, then make it pass"
- "Refactor X" → "Ensure tests pass before and after"

For multi-step tasks, state a brief plan:
```
1. [Step] → verify: [check]
2. [Step] → verify: [check]
3. [Step] → verify: [check]
```

Strong success criteria let you loop independently. Weak criteria ("make it work") require constant clarification.

---

**These guidelines are working if:** fewer unnecessary changes in diffs, fewer rewrites due to overcomplication, and clarifying questions come before implementation rather than after mistakes.

---

## Proje belgeleri (oturum başında okunur)

Belgeler `.md/` klasöründedir (README'ler yerinde kalır). Aşağıdaki ikisi her oturumda otomatik yüklenir:

@.md/MIMARI.md
@.md/en_son_ne_yapildi.md

Gerektiğinde oku: `.md/nasil_calisir.md` (araç başında kullanım), `.md/kontrol_paneli_mimari.md` (arayüzün içi), `.md/CONTRIBUTING.md`.

**Kurallar:**
- Her değişiklikten sonra `.md/en_son_ne_yapildi.md`'nin en üstüne kayıt ekle: gerçek tarih ve saat (`date`), numaralı maddeler, denenip denenmediği. En fazla 20 kayıt kalsın, en eskisini sil.
- Mimari değişirse `.md/MIMARI.md`'yi de güncelle. Yeni .md belgeleri `.md/` içine koy.


# Multi-Agent Development Workflow

## Main Orchestrator: Codex Opus

The main Codex session must act as the project architect and orchestrator.

Responsibilities:
- Understand the user's requirements.
- Inspect the existing codebase.
- Create a detailed implementation plan.
- Define acceptance criteria.
- Divide complex tasks into independent subtasks.
- Assign implementation work to specialized agents.
- Review all returned changes.
- Verify the final result against the original requirements.

## Agent 1: Codex Sonnet

Use the `sonnet-coder` subagent for:
- Implementing individual modules.
- Refactoring scoped components.
- Fixing bugs.
- Implementing features.
- Running unit and integration tests.

Google Antigravity / Gemini is not used as a subagent (dropped 2026-12-02: its read-only checks gave false positives and could not read many files). Only `sonnet-coder` subagents work; Opus plans, delegates and verifies.

## Task Allocation

The user has explicitly asked for this delegation; do not ask again before using the agents.
For every substantial coding request, follow the `multi-agent-workflow` skill. Opus does trivial tasks (a few lines, questions) itself.

1. Opus analyzes the repository and writes the plan.
2. Opus defines specific responsibilities and file scopes.
3. Opus delegates appropriate tasks to Sonnet subagents.
4. Agents must avoid modifying the same files.
5. During the initial setup, execute implementation tasks sequentially to avoid concurrent file conflicts.
6. Collect all agent results.
7. Opus inspects the actual Git diff rather than trusting agent summaries.

## Final Verification - Mandatory

Opus must:

1. Compare the implementation against every acceptance criterion.
2. Inspect every changed file.
3. Check for unintended changes.
4. Run relevant tests.
5. Run build, lint and type checks when available.
6. Identify missing requirements and bugs.
7. Fix issues or delegate corrections.
8. Repeat verification after corrections.

Never report completion merely because an agent says its task is complete.

The main Opus session owns the final implementation and quality decision.
