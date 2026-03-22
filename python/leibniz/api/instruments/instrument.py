


class Instrument:

    def __init__(
        self,
        name: str = "instrument",
        *,
        mass_kg: float = 0.0,
    ):
        pass

    @property
    def name(self) -> str:
        return self._name