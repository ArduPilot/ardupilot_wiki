"""
Sphinx extension to skip cross-reference label registration for versioned parameter files.

This significantly reduces memory usage and build time by not registering thousands
of labels for versioned parameter files (e.g., parameters-Copter-stable-V4.6.0.rst).

Only the latest parameters.rst files maintain full cross-linking capability.
"""

import logging
import re

from sphinx.application import Sphinx
from sphinx.environment import BuildEnvironment
from sphinx.transforms import SphinxTransform

logger = logging.getLogger(__name__)

# Pattern to match versioned parameter files
# Examples: parameters-Copter-stable-V4.6.0, parameters-Plane-beta-V4.5.1
VERSIONED_PARAM_PATTERN = re.compile(
    r'parameters-(?:Copter|Plane|Rover|Sub|Blimp|AntennaTracker|AP_Periph)'
    r'-(?:stable|beta|latest)-V?\d+\.\d+\.?\d*'
)


def is_versioned_param_file(docname: str) -> bool:
    """Check if a document is a versioned parameter file."""
    return bool(VERSIONED_PARAM_PATTERN.search(docname))


def skip_versioned_labels(app: Sphinx, env: BuildEnvironment, docname: str,
                          doctree) -> None:
    """
    Prevent cross-reference labels in a versioned parameter file from being
    registered in the standard domain (runs before SphinxDomains at 850).
    """
    if not is_versioned_param_file(docname):
        return
    if logger.isEnabledFor(logging.DEBUG):
        count = sum(1 for explicit in doctree.nametypes.values() if explicit)
        if count:
            logger.debug("Skipped %d labels for versioned file: %s", count, docname)
    doctree.nametypes.clear()


class SkipVersionedLabels(SphinxTransform):
    """Skip standard-domain label registration for versioned parameter files."""

    # Run just before SphinxDomains (850) so labels are never registered.
    default_priority = 840

    def apply(self, **kwargs) -> None:
        if is_versioned_param_file(self.env.docname):
            skip_versioned_labels(self.app, self.env, self.env.docname, self.document)


def skip_versioned_from_search(app: Sphinx, doctree) -> None:
    """
    Exclude versioned parameter pages from the Sphinx search index via
    env.metadata['nosearch'], which StandaloneHTMLBuilder.index_page() checks.
    """
    docname = app.env.docname
    if is_versioned_param_file(docname):
        app.env.metadata[docname]['nosearch'] = ''


def env_get_outdated_handler(app: Sphinx, env: BuildEnvironment,
                             added: set, changed: set, removed: set) -> list:
    """
    Handler for env-get-outdated event.
    Logs statistics about versioned parameter files being processed.

    Note: This event only allows ADDING documents to rebuild, not removing them.
    The actual optimization happens via label skipping and search exclusion.

    Returns an empty list (no additional documents to rebuild).
    """
    versioned_added = [d for d in added if is_versioned_param_file(d)]
    versioned_changed = [d for d in changed if is_versioned_param_file(d)]

    total_versioned = len(versioned_added) + len(versioned_changed)
    if total_versioned > 0:
        logger.info("Versioned params: %d new, %d changed", len(versioned_added), len(versioned_changed))

    return []  # Don't add any additional outdated docs


def setup(app: Sphinx) -> dict:
    """Setup the Sphinx extension."""
    app.add_transform(SkipVersionedLabels)
    # MetadataCollector runs on doctree-read at default priority 500.
    app.connect('doctree-read', skip_versioned_from_search, priority=900)
    app.connect('env-get-outdated', env_get_outdated_handler)

    return {
        'version': '1.0',
        'parallel_read_safe': True,
        'parallel_write_safe': True,
    }
