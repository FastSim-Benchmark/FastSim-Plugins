"""Opt-in asset binding at the trusted Server launch boundary."""
from __future__ import annotations

from dataclasses import replace
import os

from .contract import LaunchMaterial
from .launch import LaunchSourceError


def bind_launch_assets(material: LaunchMaterial, binding) -> LaunchMaterial:
    # Operators may restrict destinations; launch always requires a scoped job token.
    allowed = {item.strip().rstrip('/') for item in os.environ.get('FASTSIM_DATA_SERVICES', '').split(',') if item.strip()}
    service_url = binding.service_url.rstrip('/')
    if allowed and service_url not in allowed:
        raise LaunchSourceError('data_service_not_allowed', 'The data service is not configured on this simulation server', status_code=403)
    if not getattr(binding, 'job_id', None) or not getattr(binding, 'job_token', None):
        raise LaunchSourceError('data_job_required', 'Browser data bindings require a scoped data-service job credential', status_code=403)
    try:
        from fastsim_assets_client import AssetsClient, bind_assets, normalize_results_prefix, result_write_prefix
        results_prefix = normalize_results_prefix(getattr(binding, "results_prefix", ""))
        from urllib.parse import quote
        client = AssetsClient(service_url, token=binding.job_token)
        try:
            job = client.request('GET', 'jobs/' + quote(binding.job_id, safe=''))
        finally:
            client.close()
        if (job['job_id'] != binding.job_id or job.get('authenticated_job_id') != binding.job_id
                or job['asset_library'] != binding.asset_library
                or job.get('result_library') != binding.result_library
                or job.get('write_prefix') != (result_write_prefix(results_prefix, binding.job_id) if binding.result_library else None)):
            raise LaunchSourceError('data_job_scope_mismatch', 'The data job does not authorize this asset/result binding', status_code=403)
        path, project, report = bind_assets(material.config_path, service_url=service_url, asset_library=binding.asset_library, config_text=material.config_text, token=binding.job_token)
    except LaunchSourceError:
        raise
    except ImportError:
        raise LaunchSourceError('assets_client_unavailable', 'The optional fastsim-assets client is not installed', status_code=503) from None
    except Exception:
        raise LaunchSourceError('assets_prepare_failed', 'The selected asset library could not be prepared; inspect the data service and storage connectivity') from None
    return replace(material, config_path=path, config_text=None, source_base=None, isolated_upload=False, asset_project_path=project, assets_report=report, result_service_url=service_url if binding.result_library else None, result_library=binding.result_library, results_prefix=results_prefix, data_job_id=binding.job_id, data_job_token=binding.job_token, bound_config_path=path)


def start_result_upload(material: LaunchMaterial, registry=None, generation=0) -> LaunchMaterial:
    if not material.result_library:
        return material
    if material.run_output_root is None:
        raise LaunchSourceError('result_output_unavailable', 'The simulation server must configure an output root for result uploads')
    from fastsim_assets_client.outputs import ResultUploadSession
    session = ResultUploadSession(material.result_service_url, material.result_library, material.run_output_root, run_id=material.data_job_id, token=material.data_job_token, asset_report=material.assets_report, results_prefix=material.results_prefix, journal_callback=(lambda directory: registry.register(directory, generation)) if registry is not None else None, recover_existing=registry is None, cleanup_policy=os.environ.get("FASTSIM_RESULT_UPLOAD_CLEANUP", "retain"))
    return replace(material, result_upload=session)
