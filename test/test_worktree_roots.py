"""A worktree's install never reconciles the main workspace's configuration."""

from pathlib import Path

import pytest

from iii_drone_configuration.reconciliation import (
    ReconciliationError,
    refuse_main_workspace_roots_from_worktree,
    worktree_of,
)


def _layout(tmp_path: Path) -> tuple[Path, Path, Path]:
    main = tmp_path / "ws"
    worktree = main / ".worktrees" / "feature"
    contract = worktree / "install" / "iii_drone_configuration" / "share" / "iii_drone_configuration" / "contract"
    contract.mkdir(parents=True)
    return main, worktree, contract


def test_worktree_of(tmp_path):
    main, worktree, contract = _layout(tmp_path)
    assert worktree_of(contract) == worktree
    assert worktree_of(main / "install" / "iii_drone_configuration") is None


def test_a_worktree_install_refuses_the_main_workspace_roots(tmp_path):
    main, worktree, contract = _layout(tmp_path)
    with pytest.raises(ReconciliationError, match="setup/paths.bash"):
        refuse_main_workspace_roots_from_worktree(contract, {"living sets": main / ".config" / "iii_drone"})
    with pytest.raises(ReconciliationError, match="operations"):
        refuse_main_workspace_roots_from_worktree(
            contract, {"living sets": worktree / ".config", "operations": main / ".iii" / "operations"}
        )


def test_a_worktree_install_uses_its_own_or_private_roots(tmp_path):
    main, worktree, contract = _layout(tmp_path)
    refuse_main_workspace_roots_from_worktree(
        contract, {"living sets": worktree / ".config" / "iii_drone", "operations": worktree / ".iii" / "operations"}
    )
    refuse_main_workspace_roots_from_worktree(contract, {"living sets": tmp_path / "private" / "iii_drone"})


def test_the_main_install_keeps_the_main_roots(tmp_path):
    main, _, _ = _layout(tmp_path)
    contract = main / "install" / "iii_drone_configuration" / "share" / "iii_drone_configuration" / "contract"
    refuse_main_workspace_roots_from_worktree(contract, {"living sets": main / ".config" / "iii_drone"})
