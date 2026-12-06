"""Report the lifetime of each physical contact pair in the editor's API console."""
from kinetica.plugin import on_contact_begin, on_contact_end


@on_contact_begin
def touched(scene, hit):
    print(f"{hit['time']:.3f} с: объекты {hit['a']} и {hit['b']} коснулись. Импульс {hit['impulse']:.3f} Н·с.")


@on_contact_end
def separated(scene, hit):
    print(f"{hit['time']:.3f} с: объекты {hit['a']} и {hit['b']} разошлись.")
