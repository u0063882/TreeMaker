"""Preserve dataset-surface extraction across supported PyVista versions."""
from inspect import signature


def extract_surface(dataset):
    method = dataset.extract_surface
    if "algorithm" in signature(method).parameters:
        return method(algorithm="dataset_surface")
    return method()
