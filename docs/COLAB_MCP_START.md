# Starting RL study 1 through the Colab MCP route

Operating procedure for running the RL gait study 1 notebook on Colab with
an agent driving it through the Colab MCP server. Related:
[RL_GAIT_PREREGISTRATION.md](RL_GAIT_PREREGISTRATION.md).

## Verified setup

- MCP server: `googlecolab/colab-mcp`, launched with `uvx`.
- Client: Claude Code on the user's Mac. The config is
  `~/work/colab-mcp-mac/mcp.json` on that machine.
- Probe of 2026-12-30:
  - Calling `open_colab_browser_connection` returned `true`.
  - Seven tools were exposed: `add_code_cell`, `add_text_cell`,
    `delete_cell`, `get_cells`, `move_cell`, `run_code_cell`, `update_cell`.
  - A probe cell was executed and its output was retrieved.
  - The connected runtime had no GPU (`nvidia-smi` absent).
- Switching the runtime type to GPU cannot be done through the MCP tools.
  It is the one manual step, and it belongs to the user.

## Procedure

1. **User (manual):** open the Google Drive notebook
   "colab_rl_gait.ipynb" (in the Drive folder "AI成果物", subfolder
   "rl-gait-study1") in Colab with a GPU runtime
   selected (Runtime > Change runtime type), and leave the tab open.
2. **Agent:** call `open_colab_browser_connection` and confirm it returns
   `true`.
3. **Agent:** verify the GPU with a probe cell running `nvidia-smi -L`.
   Record the reported GPU model in the run notes. If the command is absent,
   the runtime is still CPU-only: ask the user to change the runtime type
   (step 1) and reconnect.
4. **Agent:** inspect the notebook with `get_cells` to read the cell order
   and contents before running anything.
5. **Agent:** run the cells in order with `run_code_cell`, reading each
   cell's output before starting the next.
6. **Interruption:** checkpoints are written to Drive. If the session is
   interrupted (disconnect, runtime recycle), reconnect per steps 1-4 and
   resume following the notebook's own resume logic. Do not re-order or
   skip cells to force a resume.
7. **On completion:** collect the registered evaluation output and the
   stochastic diagnostic output from the notebook, and report them to the
   user as printed.

## Not yet verified

- The GPU model is unknown until measured in step 3 of a real start.
- Behaviour of very long cells (a long `run_code_cell` call, including how
  the MCP call and the browser connection behave over its duration) has not
  been tested.
