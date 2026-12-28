# encoding: utf-8
# compiler_optimizations.py -- main entry point for configuring C/C++ compilers
# Copyright (C) 2021 a1batross
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.

try: from fwgslib import get_flags_by_type, get_flags_by_compiler
except: from waflib.extras.fwgslib import get_flags_by_type, get_flags_by_compiler
from waflib.Configure import conf
from waflib import Logs

'''
Flags can be overriden and new types can be added
by importing this as normal Python module

Example:
#!/usr/bin/env python
from waflib.extras import compiler_optimizations

compiler_optimizations.VALID_BUILD_TYPES += 'gottagofast'
compiler_optimizations.CFLAGS['gottagofast'] = {
	'gcc': ['-Ogentoo']
}
'''

VALID_BUILD_TYPES = ['fastnative', 'fast', 'release', 'debug', 'nooptimize', 'sanitize', 'none']

# [SEC-OPT] build types that produce optimized "shipping" binaries
RELEASE_BUILD_TYPES = ['fastnative', 'fast', 'release']

VALID_SIMD = ['default', 'sse2', 'avx', 'avx2']
VALID_PGO = ['off', 'instrument', 'optimize']

LINKFLAGS = {
	'common': {
		'msvc':  ['/DEBUG'], # always create PDB, doesn't affect result binaries
		'clang': ['-fvisibility=hidden'],
		'gcc':   ['-Wl,--no-undefined'],
		'owcc':  ['-Wl,option stack=512k', '-fvisibility=hidden']
	},
	# [SEC-OPT] /DEBUG implies /OPT:NOREF,NOICF; re-enable dead code removal and COMDAT folding explicitly
	'fast': {
		'msvc':  ['/OPT:REF', '/OPT:ICF']
	},
	'fastnative': {
		'msvc':  ['/OPT:REF', '/OPT:ICF']
	},
	'release': {
		'msvc':  ['/OPT:REF', '/OPT:ICF']
	},
	'sanitize': {
		'clang': ['-fsanitize=undefined', '-fsanitize=address'],
		'gcc':   ['-fsanitize=undefined', '-fsanitize=address'],
	}
}

CFLAGS = {
	'common': {
		# [SEC-OPT] '/Zc:threadSafeInit-' (XP workaround) moved to get_optimization_flags, 32-bit only
		'msvc':    ['/D_USING_V110_SDK71_', '/Zi', '/FS'],
		'clang':   ['-fno-strict-aliasing', '-fvisibility=hidden'],
		'gcc':     ['-fno-strict-aliasing', '-fvisibility=hidden'],
		'owcc':	   ['-fno-short-enum', '-ffloat-store', '-g0']
	},
	'fast': {
		'msvc':	   ['/O2', '/Oy', '/MT', '/Gw'], # [SEC-OPT] /Gw
		'gcc':	   ['-Ofast'],
		'clang':   ['-Ofast'],
		'default': ['-O3']
	},
	'fastnative': {
		'msvc':    ['/O2', '/Oy', '/MT', '/Gw'], # [SEC-OPT] /Gw
		'gcc':     ['-O2', '-march=native', '-funsafe-math-optimizations', '-funsafe-loop-optimizations', '-fomit-frame-pointer'],
		'clang':   ['-O2', '-march=native'],
		'default': ['-O3']
	},
	'release': {
		'msvc':    ['/O2', '/MT', '/Gw'], # [SEC-OPT] /Gw
		'owcc':    ['-O3', '-fomit-leaf-frame-pointer', '-fomit-frame-pointer', '-finline-functions', '-finline-limit=512'],
		'default': ['-O2', '-funsafe-math-optimizations', '-ftree-vectorize', '-ffast-math']
	},
	'debug': {
		'msvc':    ['/Od', '/MTd'],
		'owcc':    ['-g', '-O0', '-fno-omit-frame-pointer', '-funwind-tables', '-fno-omit-leaf-frame-pointer'],
		'default': ['-g', '-O0'] #, '-ftree-vectorize', '-ffast-math']
	},
	'sanitize': {
		'msvc':    ['/Od', '/RTC1', '/MT'],
		'gcc':     ['-Og', '-fsanitize=undefined', '-fsanitize=address'],
		'clang':   ['-O0', '-fsanitize=undefined', '-fsanitize=address'],
		'default': ['-O0']
	},
	'nooptimize': {
		'msvc':    ['/Od', '/MT'],
		'default': ['-O0']
	}
}

LTO_CFLAGS = {
	'msvc':  ['/GL'],
	'gcc':   ['-flto'],
	'clang': ['-flto']
}

LTO_LINKFLAGS = {
	'msvc':  ['/LTCG'],
	'gcc':   ['-flto'],
	'clang': ['-flto']
}

POLLY_CFLAGS = {
	'gcc':   ['-fgraphite-identity'],
	'clang': ['-mllvm', '-polly']
	# msvc sosat :(
}

def options(opt):
	grp = opt.add_option_group('Compiler optimization options')

	grp.add_option('-T', '--build-type', action='store', dest='BUILD_TYPE', default=None,
		help = 'build type: debug, release or none(custom flags)')

	grp.add_option('--enable-lto', action = 'store_true', dest = 'LTO', default = False,
		help = 'enable Link Time Optimization if possible [default: %default]')

	grp.add_option('--enable-poly-opt', action = 'store_true', dest = 'POLLY', default = False,
		help = 'enable polyhedral optimization if possible [default: %default]')

	# [SEC-OPT] opt-in optimization options, defaults keep stock behaviour
	grp.add_option('--simd', action = 'store', dest = 'SIMD', type = 'choice', choices = VALID_SIMD, default = 'default',
		help = 'x86 SIMD baseline applied to ALL targets: %s. Client and server (and any build they play with) MUST use the same --simd, or prediction may mismatch [default: %%default]' % ', '.join(VALID_SIMD))

	grp.add_option('--pgo', action = 'store', dest = 'PGO', type = 'choice', choices = VALID_PGO, default = 'off',
		help = 'MSVC profile guided optimization (requires --enable-lto): %s [default: %%default]' % ', '.join(VALID_PGO))

	grp.add_option('--simd-quaternion', action = 'store_true', dest = 'SIMD_QUATERNION', default = False,
		help = 'use SIMD quaternion math paths (defines SOURCE_SIMD_QUATERNION) [default: %default]')

def configure(conf):
	conf.start_msg('Build type')
	if conf.options.BUILD_TYPE == None:
		conf.end_msg('not set', color='RED')
		conf.fatal('Set a build type, for example "-T release"')
	elif not conf.options.BUILD_TYPE in VALID_BUILD_TYPES:
		conf.end_msg(conf.options.BUILD_TYPE, color='RED')
		conf.fatal('Invalid build type. Valid are: %s' % ', '.join(VALID_BUILD_TYPES))
	conf.end_msg(conf.options.BUILD_TYPE)

	conf.msg('LTO build', 'yes' if conf.options.LTO else 'no')
	conf.msg('PolyOpt build', 'yes' if conf.options.POLLY else 'no')
	conf.msg('SIMD baseline', conf.options.SIMD) # [SEC-OPT]
	conf.msg('PGO', conf.options.PGO) # [SEC-OPT]
	conf.msg('SIMD quaternion', 'yes' if conf.options.SIMD_QUATERNION else 'no') # [SEC-OPT]

	# [SEC-OPT] compiler isn't known yet here, MSVC-only check happens in get_optimization_flags
	if conf.options.PGO != 'off' and not conf.options.LTO:
		conf.fatal('--pgo=%s requires --enable-lto' % conf.options.PGO)

	conf.env.SIMD = conf.options.SIMD
	conf.env.PGO = conf.options.PGO
	conf.env.SIMD_QUATERNION = conf.options.SIMD_QUATERNION

	# -march=native should not be used
	if conf.options.BUILD_TYPE.startswith('fast'):
		Logs.warn('WARNING: \'%s\' build type should not be used in release builds', conf.options.BUILD_TYPE)

	try:
		conf.env.CC_VERSION[0]
	except IndexError:
		conf.env.CC_VERSION = (0,)

@conf
def get_optimization_flags(conf):
	'''Returns a list of compile flags,
	depending on build type and options set by user

	NOTE: it doesn't filter out unsupported flags

	:returns: tuple of cflags and linkflags
	'''
	linkflags = conf.get_flags_by_type(LINKFLAGS, conf.options.BUILD_TYPE, conf.env.COMPILER_CC, conf.env.CC_VERSION[0])

	cflags = conf.get_flags_by_type(CFLAGS, conf.options.BUILD_TYPE, conf.env.COMPILER_CC, conf.env.CC_VERSION[0])

	is_msvc = conf.env.COMPILER_CC == 'msvc'
	is_release = conf.options.BUILD_TYPE in RELEASE_BUILD_TYPES

	# [SEC-OPT] disable thread-safe local static init only for 32-bit MSVC (Windows XP workaround)
	if is_msvc and conf.env.DEST_CPU == 'x86':
		cflags += ['/Zc:threadSafeInit-']

	# [SEC-OPT] PGO is MSVC-only
	if conf.options.PGO != 'off' and not is_msvc:
		conf.fatal('--pgo=%s is only supported with MSVC (current compiler: %s)' % (conf.options.PGO, conf.env.COMPILER_CC))

	if conf.options.LTO:
		if is_msvc and conf.options.PGO != 'off':
			# [SEC-OPT] modern spelling of /LTCG:PGInstrument and /LTCG:PGOptimize
			if conf.options.PGO == 'instrument':
				linkflags += ['/LTCG', '/GENPROFILE']
			else:
				linkflags += ['/LTCG', '/USEPROFILE']
		else:
			linkflags+= conf.get_flags_by_compiler(LTO_LINKFLAGS, conf.env.COMPILER_CC)
		cflags   += conf.get_flags_by_compiler(LTO_CFLAGS, conf.env.COMPILER_CC)

		# [SEC-OPT] lib.exe must know about /GL objects, otherwise it warns and LTCG may be lost
		if is_msvc:
			conf.env.append_unique('ARFLAGS', ['/LTCG'])

	if conf.options.POLLY:
		cflags   += conf.get_flags_by_compiler(POLLY_CFLAGS, conf.env.COMPILER_CC)

	# [SEC-OPT] Linux GCC: call through GOT directly instead of PLT stubs (gcc >= 6)
	if is_release and conf.env.COMPILER_CC == 'gcc' and conf.env.DEST_OS == 'linux':
		try: gcc_major = int(conf.env.CC_VERSION[0])
		except (ValueError, TypeError, IndexError): gcc_major = 0
		if gcc_major >= 6:
			cflags += ['-fno-plt']

	return cflags, linkflags

@conf
def get_simd_flags(conf):
	'''[SEC-OPT] Returns SIMD baseline compile flags for --simd.
	Must be applied identically to every target (client/server prediction consistency).

	:returns: list of flags, or None for "keep the stock flags"
	'''
	simd = conf.options.SIMD
	if simd == 'default':
		return None

	cpu = conf.env.DEST_CPU
	if cpu not in ['x86', 'x86_64', 'amd64']:
		Logs.warn('WARNING: --simd=%s ignored on %s' % (simd, cpu))
		return []

	if conf.env.COMPILER_CC == 'msvc':
		if simd == 'sse2':
			# x64 always has SSE2, /arch:SSE2 is x86 only
			return ['/arch:SSE2'] if cpu == 'x86' else []
		if simd == 'avx2':
			# [SEC-OPT] MSVC has no switch to disable FMA contraction under /fp:fast (which the engine uses),
			# and /arch:AVX2 lets it emit FMA, changing float results. Fall back to /arch:AVX (no FMA).
			Logs.warn('WARNING: --simd=avx2 on MSVC uses /arch:AVX: FMA contraction can\'t be disabled under /fp:fast')
			return ['/arch:AVX']
		return ['/arch:AVX']

	return {
		'sse2': ['-msse2'],
		'avx':  ['-mavx'],
		# ~x86-64-v3, works on older GCC/Clang too; -ffp-contract=off keeps FMA from changing float results
		'avx2': ['-mavx2', '-mfma', '-mf16c', '-mbmi', '-mbmi2', '-mlzcnt', '-mmovbe', '-ffp-contract=off']
	}[simd]
