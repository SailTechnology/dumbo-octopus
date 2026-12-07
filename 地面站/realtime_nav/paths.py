from pathlib import Path

PROJECT = Path(__file__).resolve().parents[2]
FROZEN = Path(__file__).resolve().parent / 'algorithm'
EVIDENCE = PROJECT / 'outputs/定位集成_1.1.4_20261204'
MODEL = FROZEN / 'data/model.json'
MODEL_SHA = '1df164e4c330255fb437080c95c6ec1eb125f066357ef6e5fedb30b64471197d'
