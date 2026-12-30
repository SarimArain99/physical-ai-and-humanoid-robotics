#!/usr/bin/env node
/**
 * Build the bundled book chunks used by the card-free BM25 retrieval.
 *
 * Reads the chapter markdown from frontend/docs/ (TEXTBOOK_DOCS_PATH
 * overrides), chunks it with the same chunkMarkdown() the old Qdrant
 * ingest used, and writes ../book-chunks.js — a plain ES module the API
 * imports directly. No embedding API, no external vector DB, no card:
 * the whole book is ~481 chunks, small enough to ship with the code.
 *
 * Re-run after editing any chapter:
 *   node scripts/build-chunks.js
 * then commit the regenerated book-chunks.js.
 */

import fs from "fs";
import path from "path";
import { fileURLToPath } from "url";
const __dirname = path.dirname(fileURLToPath(import.meta.url));
const DOCS_DIR = process.env.TEXTBOOK_DOCS_PATH || path.join(__dirname, "..", "..", "frontend", "docs");
const OUT_FILE = path.join(__dirname, "..", "book-chunks.js");

// retrieval.js imports book-chunks.js, so on a fresh checkout the file
// must exist before retrieval.js can load — seed a placeholder first.
if (!fs.existsSync(OUT_FILE)) {
  fs.writeFileSync(OUT_FILE, "export const BOOK_CHUNKS = [];\n");
}
const { chunkMarkdown } = await import("../retrieval.js");

function listMarkdownFiles(dir, base = dir) {
  const out = [];
  for (const entry of fs.readdirSync(dir, { withFileTypes: true }).sort((a, b) => a.name.localeCompare(b.name))) {
    const full = path.join(dir, entry.name);
    if (entry.isDirectory()) out.push(...listMarkdownFiles(full, base));
    else if (entry.isFile() && /\.mdx?$/.test(entry.name)) out.push(path.relative(base, full));
  }
  return out;
}

if (!fs.existsSync(DOCS_DIR)) {
  console.error(`[build-chunks] ERROR: Docs folder not found: ${DOCS_DIR}`);
  process.exit(1);
}

const files = listMarkdownFiles(DOCS_DIR);
const chunks = [];
for (const rel of files) {
  const content = fs.readFileSync(path.join(DOCS_DIR, rel), "utf-8");
  for (const chunk of chunkMarkdown(rel, content)) {
    chunks.push({
      chapter: chunk.chapter,
      week: chunk.week,
      title: chunk.title,
      heading: chunk.heading,
      url: chunk.url,
      text: chunk.text,
    });
  }
}

const body = `/**
 * GENERATED FILE — do not edit by hand.
 * Bundled Physical AI textbook chunks for card-free BM25 retrieval
 * (see retrieval.js). Regenerate after chapter edits:
 *   node scripts/build-chunks.js
 * Source: frontend/docs/ (${files.length} chapter files, ${chunks.length} chunks).
 */

export const BOOK_CHUNKS = ${JSON.stringify(chunks, null, 1)};
`;

fs.writeFileSync(OUT_FILE, body);
console.log(`[build-chunks] Wrote ${chunks.length} chunks from ${files.length} files to ${OUT_FILE} (${Math.round(body.length / 1024)} KB).`);
