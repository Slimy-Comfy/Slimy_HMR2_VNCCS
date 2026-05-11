/**
 * Slimy_HMR2_VNCCS — HMR2 → PoseStudio Pose Converter
 * Node UI: multiline text area + download button
 */

import { app } from "../../scripts/app.js";

app.registerExtension({
    name: "Slimy.HMR2ToPose",

    async beforeRegisterNodeDef(nodeType, nodeData, app) {
        if (nodeData.name !== "Slimy_HMR2_VNCCS") return;

        const onNodeCreated = nodeType.prototype.onNodeCreated;
        nodeType.prototype.onNodeCreated = function () {
            if (onNodeCreated) onNodeCreated.apply(this, arguments);

            const node = this;

            // ── 入力プレビュー ────────────────────────────────────────────
            const previewArea = document.createElement("textarea");
            previewArea.style.cssText = `
                flex: 1;
                min-height: 60px;
                width: 100%;
                background: #0d0d1a;
                color: #a0c8ff;
                border: 1px solid rgba(76,120,175,0.3);
                border-radius: 6px;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 11px;
                line-height: 1.5;
                padding: 8px;
                resize: none;
                box-sizing: border-box;
                white-space: pre;
                overflow: auto;
            `;
            previewArea.readOnly = true;
            previewArea.placeholder = "Press Run to start.";

            // ── テキストエリア ────────────────────────────────────────────
            const textarea = document.createElement("textarea");
            textarea.style.cssText = `
                flex: 1;
                min-height: 60px;
                width: 100%;
                background: #0d0d1a;
                color: #c8f0d0;
                border: 1px solid rgba(76,175,125,0.3);
                border-radius: 6px;
                font-family: 'JetBrains Mono', 'Fira Code', monospace;
                font-size: 11px;
                line-height: 1.5;
                padding: 8px;
                resize: none;
                box-sizing: border-box;
                white-space: pre;
                overflow: auto;
            `;
            textarea.readOnly = true;
            textarea.placeholder = "Press Run to start.";

            // ── DLボタン ──────────────────────────────────────────────────
            const dlBtn = document.createElement("button");
            dlBtn.textContent = "💾 Export VNCCS PoseData";
            dlBtn.style.cssText = `
                width: 100%;
                margin-top: 6px;
                padding: 8px 0;
                background: rgba(76,175,125,0.15);
                color: #4caf7d;
                border: 1px solid rgba(76,175,125,0.4);
                border-radius: 6px;
                font-size: 13px;
                cursor: pointer;
                transition: background 0.2s;
            `;
            dlBtn.onmouseover = () => dlBtn.style.background = "rgba(76,175,125,0.3)";
            dlBtn.onmouseout  = () => dlBtn.style.background = "rgba(76,175,125,0.15)";

            dlBtn.addEventListener("click", () => {
                const text = textarea.value.trim();
                if (!text || text.startsWith("エラー") || text.startsWith("JSON")) {
                    alert("有効なpose JSONがありません");
                    return;
                }
                const blob = new Blob([text], { type: "application/json" });
                const url  = URL.createObjectURL(blob);
                const a    = document.createElement("a");
                a.href     = url;
                a.download = `debug_${Date.now()}.json`;
                a.click();
                URL.revokeObjectURL(url);
            });

            // ── ラッパー ──────────────────────────────────────────────────
            const wrap = document.createElement("div");
            wrap.style.cssText = "display: flex; flex-direction: column; gap: 4px; padding: 4px; box-sizing: border-box; width: 100%; height: 100%;";
            wrap.appendChild(previewArea);
            wrap.appendChild(textarea);
            wrap.appendChild(dlBtn);

            // ── DOMウィジェット追加 ───────────────────────────────────────
            node.addDOMWidget("pose_output", "pose_output", wrap, { serialize: false });
            // ── 初期サイズ（リロード時も枠が小さくならないよう固定）
            node.size = [320, 400];
            node.setDirtyCanvas(true, true);

            // ── 実行開始時にクリア ────────────────────────────────────
            const onExecutionStart = node.onExecutionStart;
            node.onExecutionStart = function () {
                if (onExecutionStart) onExecutionStart.apply(this, arguments);
                previewArea.value = "";
                textarea.value    = "";
            };

            // ── 実行結果をテキストエリアに反映 ───────────────────────────
            const onExecuted = node.onExecuted;
            node.onExecuted = function (message) {
                if (onExecuted) onExecuted.apply(this, arguments);
                const debugMsg = message?.debug_json;
                if (debugMsg && debugMsg.length > 0) {
                    previewArea.value = debugMsg[0];
                }
                const texts = message?.text;
                if (texts && texts.length > 0) {
                    textarea.value = texts[0];
                }
                const preview = message?.input_preview;
                if (preview && preview.length > 0) {
                    previewArea.value = preview[0];
                }
            };
        };
    },
});
