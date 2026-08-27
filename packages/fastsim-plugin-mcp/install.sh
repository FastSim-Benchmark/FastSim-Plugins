#!/usr/bin/env bash
set -euo pipefail

package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
data_root="${XDG_DATA_HOME:-${HOME}/.local/share}"
install_root="${FASTSIM_MCP_INSTALL_ROOT:-${data_root}/fastsim/mcp}"
bin_root="${FASTSIM_MCP_BIN_DIR:-${HOME}/.local/bin}"
gateway="${install_root}/bin/fastsim-mcp"
managed_marker="${install_root}/.fastsim-mcp-managed"

mkdir -p -- "$(dirname -- "${install_root}")" "${bin_root}"
if [[ -e "${install_root}" ]]; then
    environment_metadata=""
    if [[ -f "${install_root}/pyvenv.cfg" ]]; then
        environment_metadata="${install_root}/pyvenv.cfg"
    elif [[ -f "${install_root}/conda-meta/history" ]]; then
        environment_metadata="${install_root}/conda-meta/history"
    fi
    if [[ ! -d "${install_root}" || ! -O "${install_root}" || ! -f "${managed_marker}" || \
          -z "${environment_metadata}" || ! -x "${install_root}/bin/python" ]]; then
        printf '%s is not a FastSim MCP managed environment; refusing to modify it.\n' "${install_root}" >&2
        exit 2
    fi
else
    python_cmd=""
    bootstrap_mode=""
    if [[ -n "${PYTHON:-}" ]]; then
        if ! command -v -- "${PYTHON}" >/dev/null 2>&1 || ! "${PYTHON}" -c \
            'import ensurepip, sys, venv; raise SystemExit(0 if (3, 11) <= sys.version_info[:2] < (3, 13) else 1)' \
            >/dev/null 2>&1; then
            printf 'PYTHON must point to Python 3.11 or 3.12 with venv support.\n' >&2
            exit 2
        fi
        python_cmd="$(command -v -- "${PYTHON}")"
        bootstrap_mode="venv"
    else
        for candidate in python3.12 python3.11; do
            if command -v -- "${candidate}" >/dev/null 2>&1 && "${candidate}" -c \
                'import ensurepip, os, sys, venv; compatible = (3, 11) <= sys.version_info[:2] < (3, 13); conda = os.path.isfile(os.path.join(sys.prefix, "conda-meta", "history")); raise SystemExit(0 if compatible and not conda else 1)' \
                >/dev/null 2>&1; then
                python_cmd="$(command -v -- "${candidate}")"
                bootstrap_mode="venv"
                break
            fi
        done
        if [[ -z "${bootstrap_mode}" ]] && command -v conda >/dev/null 2>&1; then
            bootstrap_mode="conda"
        fi
    fi

    if [[ "${bootstrap_mode}" == "venv" ]]; then
        "${python_cmd}" -m venv "${install_root}"
    elif [[ "${bootstrap_mode}" == "conda" ]]; then
        printf 'Creating a dedicated FastSim MCP Python environment.\n'
        conda create --yes --quiet --prefix "${install_root}" 'python=3.12' pip
    else
        printf 'FastSim MCP requires Python 3.11/3.12 or Conda to create its dedicated environment.\n' >&2
        exit 2
    fi
    printf 'fastsim-plugin-mcp managed environment\n' > "${managed_marker}"
fi
PIP_DISABLE_PIP_VERSION_CHECK=1 "${install_root}/bin/python" -m pip install --upgrade --quiet "${package_dir}"

link_path="${bin_root}/fastsim-mcp"
if [[ -e "${link_path}" && ! -L "${link_path}" ]]; then
    printf 'Cannot install %s because it already exists and is not a symbolic link.\n' "${link_path}" >&2
    exit 2
fi
ln -sfn -- "${gateway}" "${link_path}"

printf 'Installed FastSim MCP in %s\n' "${install_root}"
if [[ ":${PATH}:" != *":${bin_root}:"* ]]; then
    printf 'Add %s to PATH to run fastsim-mcp directly.\n' "${bin_root}"
fi

exec "${gateway}" setup "$@"
