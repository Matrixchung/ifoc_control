from pathlib import Path

from setuptools import find_packages, setup


ROOT = Path(__file__).resolve().parent
PACKAGE_ROOT = ROOT.parent
PROJECT_ROOT = PACKAGE_ROOT.parent
README = (PROJECT_ROOT / "README.md").read_text(encoding="utf-8")


setup(
    name="ifoc",
    version="0.1.0",
    description="Python client package for the iFOC control backend",
    long_description=README,
    long_description_content_type="text/markdown",
    author="Matrixchung",
    python_requires=">=3.10",
    package_dir={"": str(PACKAGE_ROOT)},
    packages=find_packages(where=str(PACKAGE_ROOT), include=["ifoc", "ifoc.*"]),
    extras_require={
        "demo": ["rich>=13.0"],
    },
    keywords=["ifoc", "motor", "control", "dronecan", "vofa"],
)
