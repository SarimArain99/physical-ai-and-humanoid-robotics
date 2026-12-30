/**
 * Card-free bundled retrieval tests (BM25 over book-chunks.js).
 * Run: npm test   (node --test)
 */
import { test } from "node:test";
import assert from "node:assert/strict";
import { searchBook, getRagStatus, checkRagReachable, buildGroundedSystemPrompt } from "../retrieval.js";
import { BOOK_CHUNKS } from "../book-chunks.js";

test("bundled chunks are present and shaped like the old Qdrant payload", () => {
  assert.ok(BOOK_CHUNKS.length > 400, `expected >400 chunks, got ${BOOK_CHUNKS.length}`);
  for (const chunk of BOOK_CHUNKS) {
    assert.equal(typeof chunk.chapter, "string");
    assert.equal(typeof chunk.week, "number");
    assert.equal(typeof chunk.title, "string");
    assert.equal(typeof chunk.url, "string");
    assert.ok(chunk.text.length > 0);
  }
});

test("ROS 2 nodes/topics question retrieves Week 3 first", async () => {
  const r = await searchBook("What is ROS 2 and how do nodes and topics work?");
  assert.equal(r.available, true);
  assert.ok(r.sources.length > 0);
  assert.equal(r.sources[0].week, 3);
  assert.match(r.sources[0].url, /\/docs\/week3\//);
});

test("Gazebo question retrieves the Week 6 Gazebo chapter in top-k", async () => {
  const r = await searchBook("How does Gazebo simulation work for robots?");
  assert.ok(r.sources.some((s) => s.week === 6), JSON.stringify(r.sources.map((s) => s.week)));
});

test("Isaac Sim question retrieves Week 7/8", async () => {
  const r = await searchBook("What is NVIDIA Isaac Sim?");
  assert.ok(r.sources.length > 0);
  assert.ok(r.sources.some((s) => [7, 8].includes(s.week)), JSON.stringify(r.sources.map((s) => s.week)));
});

test("sources keep the frontend contract fields", async () => {
  const r = await searchBook("sim to real transfer");
  assert.ok(r.sources.length > 0);
  for (const s of r.sources) {
    for (const field of ["chapter", "week", "title", "heading", "url", "text", "score"]) {
      assert.ok(field in s, `missing ${field}`);
    }
    assert.equal(typeof s.score, "number");
  }
  // Scores are ranked descending.
  const scores = r.sources.map((s) => s.score);
  assert.deepEqual(scores, [...scores].sort((a, b) => b - a));
});

test("irrelevant questions return no sources, not weak matches", async () => {
  for (const q of ["What is the capital of France?", "How do I bake a chocolate cake?"]) {
    const r = await searchBook(q);
    assert.equal(r.available, true);
    assert.deepEqual(r.sources, [], q);
  }
});

test("rag status reports bundled mode without any Qdrant env", async () => {
  const status = getRagStatus();
  assert.equal(status.mode, "bundled-bm25");
  assert.equal(status.chunks, BOOK_CHUNKS.length);
  const probe = await checkRagReachable();
  assert.equal(probe.reachable, true);
});

test("grounded prompt cites retrieved passages", async () => {
  const r = await searchBook("What are ROS 2 services and actions?");
  const prompt = buildGroundedSystemPrompt(r.sources);
  assert.match(prompt, /Retrieved passages:/);
  assert.match(prompt, /Week 4/);
});
