import argparse
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from importlib.resources import files

import em
from ament_index_python.packages import get_package_share_directory
from ros2cli.verb import VerbExtension


def camel_to_snake(name):
    s1 = re.sub('(.)([A-Z][a-z]+)', r'\1_\2', name)
    return re.sub('([a-z0-9])([A-Z])', r'\1_\2', s1).lower()

class GenerateBridgePluginsVerb(VerbExtension):
    """Generate R2A service bridge plugins for Bridge mode.

    Topics need no plugin: the bridge carries them through generic parts, with the typesupport
    library looked up once per package. Only the R2A service bridge takes a plugin when one exists.
    """

    def add_arguments(self, parser, cli_name):
        parser.formatter_class = argparse.RawDescriptionHelpFormatter
        parser.epilog = '''Example:
  ros2 agnocast generate-bridge-plugins --service-types example_interfaces/srv/AddTwoInts
  ros2 agnocast generate-bridge-plugins --all
'''
        parser.add_argument(
            '--output-dir',
            default='./agnocast_bridge_plugins',
            help='Output directory for generated package (default: ./agnocast_bridge_plugins)'
        )
        parser.add_argument(
            '--service-types',
            nargs='+',
            metavar='TYPE',
            help='Space-separated list of service types (e.g., example_interfaces/srv/AddTwoInts)'
        )
        parser.add_argument(
            '--all',
            action='store_true',
            help='Generate for all available service types (via ros2 interface list)'
        )
        # Topics need no plugin any more. Still accepted and ignored, so that scripts that also give
        # service types keep working; given alone it is an error, as there is nothing to generate.
        parser.add_argument(
            '--message-types',
            nargs='+',
            metavar='TYPE',
            help='Ignored: topics are bridged without plugins'
        )

    def main(self, *, args):
        if args.message_types:
            print('Warning: --message-types is ignored; topics are bridged without plugins.',
                  file=sys.stderr)
            if not args.all and not args.service_types:
                # Stop here rather than let a script go on to build a package that was not made.
                print('Error: Nothing to generate: no service types given.', file=sys.stderr)
                return 1
        if not args.all and not args.service_types:
            print('Error: At least one of --service-types or --all is required.', file=sys.stderr)
            return 1

        output_dir = os.path.abspath(args.output_dir)

        service_types = self._get_all_service_types() if args.all else args.service_types
        service_types = self._validate_types(service_types)
        if not service_types:
            print('Error: No valid types provided.', file=sys.stderr)
            return 1

        print(f'Generating bridge plugins for {len(service_types)} service type(s)...')
        print(f'Output directory: {output_dir}')

        try:
            self._generate_package(output_dir, service_types)
        except Exception as e:
            print(f'Error: Failed to generate package: {e}', file=sys.stderr)
            return 1

        print(f'\nSuccessfully generated package at: {output_dir}')
        print('\nNext steps:')
        print(f'  1. colcon build --packages-select agnocast_bridge_plugins')
        print(f'  2. source install/setup.bash')
        return 0

    def _get_all_service_types(self):
        """Get all available service types via ros2 interface list."""
        opt = '-s'
        try:
            result = subprocess.run(
                ['ros2', 'interface', 'list', opt],
                capture_output=True,
                text=True,
                check=True
            )
            return [stripped for line in result.stdout.strip().split('\n') if '/' in (stripped := line.strip())]
        except subprocess.CalledProcessError as e:
            print(f'Error: Failed to run "ros2 interface list {opt}": {e}', file=sys.stderr)
            return []

    def _validate_types(self, types):
        """Validate the type format (package/srv/Type)."""
        valid_types = []
        for t in types:
            t = t.strip()
            parts = t.split('/')
            if len(parts) == 3 and parts[1] == 'srv':
                valid_types.append(t)
            else:
                print(f'Warning: Invalid service type format: {t} (expected package/srv/Type)', file=sys.stderr)
        return valid_types

    def _generate_package(self, output_dir, service_types):
        """Generate the complete colcon package."""
        src_dir = os.path.join(output_dir, 'src')
        os.makedirs(src_dir, exist_ok=True)

        package_names = {srv_type.split('/')[0] for srv_type in service_types}

        templates_pkg = files('ros2agnocast.templates')

        # Generate C++ source files
        for srv_type in service_types:
            self._generate_plugin_source(src_dir, srv_type, templates_pkg)

        # Generate CMakeLists.txt
        self._generate_cmake(output_dir, service_types, package_names, templates_pkg)

        # Generate package.xml
        self._generate_package_xml(output_dir, package_names, templates_pkg)

    def _generate_plugin_source(self, src_dir, typ, templates_pkg):
        """Generate a single plugin C++ source file."""
        flat_type = typ.replace('/', '_')
        output_file = os.path.join(src_dir, f'service_bridge_plugin_{flat_type}.cpp')

        parts = typ.split('/')
        parts[-1] = camel_to_snake(parts[-1])
        data = {
            'srv_type': typ,
            'cpp_type': typ.replace('/', '::'),
            'header_path': '/'.join(parts) + '.hpp',
            'snake_type_name': flat_type,
        }
        template_file = templates_pkg.joinpath('service_bridge_plugin.cpp.em')

        template_content = template_file.read_text()

        with open(output_file, 'w') as f:
            interpreter = em.Interpreter(output=f, globals=data)
            interpreter.string(template_content)
            interpreter.shutdown()

    def _generate_cmake(self, output_dir, service_types, package_names, templates_pkg):
        """Generate CMakeLists.txt for the plugin package."""
        output_file = os.path.join(output_dir, 'CMakeLists.txt')

        data = {
            'service_types': service_types,
            'package_names': sorted(package_names)
        }

        template_file = templates_pkg.joinpath('CMakeLists.txt.em')
        template_content = template_file.read_text()

        with open(output_file, 'w') as f:
            interpreter = em.Interpreter(output=f, globals=data)
            interpreter.string(template_content)
            interpreter.shutdown()

    def _get_ros2agnocast_version(self):
        """Get the version of the ros2agnocast package from its package.xml."""
        package_xml = os.path.join(
            get_package_share_directory('ros2agnocast'), 'package.xml')
        tree = ET.parse(package_xml)
        return tree.getroot().find('version').text

    def _generate_package_xml(self, output_dir, package_names, templates_pkg):
        """Generate package.xml for the plugin package."""
        output_file = os.path.join(output_dir, 'package.xml')

        data = {
            'package_names': sorted(package_names),
            'version': self._get_ros2agnocast_version(),
        }

        template_file = templates_pkg.joinpath('package.xml.em')
        template_content = template_file.read_text()

        with open(output_file, 'w') as f:
            interpreter = em.Interpreter(output=f, globals=data)
            interpreter.string(template_content)
            interpreter.shutdown()
