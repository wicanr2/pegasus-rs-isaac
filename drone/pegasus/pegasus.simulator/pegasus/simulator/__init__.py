"""
| Author: Marcelo Jacinto (marcelo.jacinto@tecnico.ulisboa.pt)
| License: BSD-3-Clause. Copyright (c) 2023, Marcelo Jacinto. All rights reserved.
"""

__author__ = "Marcelo Jacinto"
__email__ = "marcelo.jacinto@tecnico.ulisboa.pt"

# Isaac 6.2 移植：headless standalone 沒有 UI 擴充，extension 匯入失敗時只用 logic 模組
try:
    from .extension import Pegasus_SimulatorExtension
except ImportError:
    Pegasus_SimulatorExtension = None