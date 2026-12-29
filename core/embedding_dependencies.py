def require_torch():
    import torch

    return torch


def require_sentence_transformers():
    from sentence_transformers import SentenceTransformer, util

    return SentenceTransformer, util


def require_tqdm():
    from tqdm import tqdm

    return tqdm