from dataclasses import dataclass, field
from typing import Optional, List

@dataclass(kw_only=True)
class LeibnizObject:
    name: str
    aliases: Optional[List[str]] = None
    description: Optional[str] = None
    color: Optional[str] = None

