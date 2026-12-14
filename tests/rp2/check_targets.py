#!/usr/bin/env python3
"""Check RP23 library selection, linked sources and flash layouts."""
import json
from pathlib import Path
import re
from urllib.parse import unquote
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]


def project_links(project, name):
    description = ET.parse(project / '.project')
    assert description.findtext('name') == name, project
    links = set()
    for uri in description.findall('.//locationURI'):
        m = re.fullmatch(r'PARENT-(\d+)-PROJECT_LOC/(.+)', unquote(uri.text))
        if not m:
            continue
        path = project.parents[int(m[1]) - 1] / m[2]
        if path.is_relative_to(ROOT):
            assert path.exists(), path
            links.add(path)
    return links


def configurations(project, flag, library=None, script=None):
    names = set()
    xml = ET.parse(project / '.cproject')
    if project.parent.name in ('NvmDemo', 'NvmRecordDemo'):
        configs = xml.findall('.//cconfiguration')
        by_id = {cfg.get('id'): cfg for cfg in configs}
        assert len(configs) == len(by_id), project
        for scanner in xml.findall('.//scannerConfigBuildInfo'):
            parts = scanner.get('instanceId').split(';')
            assert set(parts) <= {x.get('id') for x in by_id[parts[0]].iter()}, project
    for cfg in xml.findall('.//configuration[@artifactName]'):
        name = cfg.get('name')
        names.add(name)
        values = [v.get('value').strip('"') for v in cfg.findall('.//listOptionValue')]
        assert values.count(flag) == values.count('RP2350') > 0, (project, name)
        if project.parent.name == 'NvmDemo':
            assert ('NVM_DEMO_USB_CDC' in values) == (name == 'Release_USB')
        if project.parent.name == 'TimerTest':
            assert ('TIMER_TEST_USB_CDC' in values) == (name == 'Release_USB')
        if library:
            profile = 'Debug' if name == 'Debug' else 'Release'
            assert {v for v in values if v.startswith('IOsonata_')} == {library}, project
            assert {v for v in values if v.startswith('../../../../lib/ioc/')} == {
                '../../../../lib/ioc/' + profile}, (project, name)
            selected = script.replace('2350', '2354') if name == 'Release_RP2354' else script
            assert {v for v in values if v.endswith('.ld')} == {
                '../../../../../ldscript/' + selected}, (project, name)
    assert names, project
    return names


def check(arch):
    family = ROOT / arch / 'RPI/RP23'
    suffix = '_RISCV' if arch == 'RISCV' else ''
    script = 'gcc_rp2350' + suffix.lower() + '.ld'
    for part, size in [('2350', 4), ('2354', 2)]:
        layout = (family / 'ldscript' / script.replace('2350', part)).read_text()
        assert f'ORIGIN = 0x10000000, LENGTH = {size}M - 8K' in layout
        base = 0x10000000 + size * 1024 * 1024 - 8192
        assert f'NVM1 (rw) : ORIGIN = 0x{base:08X}, LENGTH = 8K' in layout
        assert 'nvm1 (NOLOAD)' in layout and '__stop_nvm1 = .;' in layout
        assert 'ORIGIN = 0x20000000, LENGTH = 520K' in layout
    projects = {}
    for package in 'AB':
        target = family / ('RP235x' + package)
        lib = target / 'lib/ioc'
        name = 'IOsonata_' + target.name + suffix
        flag = 'PICO_RP2350A=' + str(int(package == 'A'))
        wizard = json.loads((lib / 'wizard.json').read_text())
        assert wizard['mcu'] == target.name.upper() + suffix
        assert wizard['lib'] == name and flag in wizard['defines']
        assert wizard['lib_path'] == '${iosonata}/' + str(lib.relative_to(ROOT)) + '/${config}'
        assert wizard['linker_script'] == '${iosonata}/' + str(family.relative_to(ROOT) / 'ldscript' / script)
        links = project_links(lib, name)
        assert family / 'src/image_def.S' in links
        assert ROOT / 'ARM/RPI/src/nvm_rp2.cpp' in links
        if arch == 'RISCV':
            assert family / 'src/hazard3.c' in links
        assert configurations(lib, flag) == {'Debug', 'Release'}
        projects[package] = {'lib': links}
        for app in (target / 'exemples').glob('*/ioc'):
            example = app.parent.name
            sources = project_links(app, example)
            assert app.parent / 'src/board.h' in sources
            profiles = configurations(app, flag, name, script)
            if example == 'NvmDemo':
                assert profiles == {'Debug', 'Release', 'Release_USB', 'Release_RP2354'}
                assert sources == {app.parent / 'src/board.h', ROOT / 'exemples/storage/nvm_demo.cpp'}
            if example == 'NvmRecordDemo':
                assert profiles == {'Debug', 'Release', 'Release_RP2354'}
                assert sources == {app.parent / 'src/board.h', ROOT / 'exemples/storage/nvm_record_demo.cpp'}
            if example == 'TimerTest':
                assert sources == {app.parent / 'src/board.h', ROOT / 'exemples/timer/timer_test.cpp'}
            projects[package][example] = (profiles, sources - {app.parent / 'src/board.h'})
    assert 'NvmRecordDemo' in projects['A']
    assert projects['A'] == projects['B'], arch
    assert 'TimerTest' in projects['A'] and 'Release_USB' in projects['A']['TimerTest'][0]
    print(arch, 'RP235xA/B libraries and', len(projects['A']) - 1, 'example pairs PASS')


if __name__ == '__main__':
    for architecture in ('ARM', 'RISCV'):
        check(architecture)
