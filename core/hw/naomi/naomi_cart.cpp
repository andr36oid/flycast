/*
	This file is part of reicast.

    reicast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    reicast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with reicast.  If not, see <https://www.gnu.org/licenses/>.
*/
// Naomi comm board emulation from mame
// https://github.com/mamedev/mame/blob/master/src/mame/machine/m3comm.cpp
// license:BSD-3-Clause
// copyright-holders:MetalliC

#include <memory>
#include "naomi_cart.h"
#include "naomi_regs.h"
#include "naomi.h"
#include "decrypt.h"
#include "naomi_roms.h"
#include "hw/flashrom/nvmem.h"
#include "m1cartridge.h"
#include "m4cartridge.h"
#include "awcartridge.h"
#include "gdcartridge.h"
#include "archive/archive.h"
#include "stdclass.h"
#include "emulator.h"
#include "cfg/option.h"
#include "oslib/oslib.h"
#include "serialize.h"
#include "card_reader.h"
#include "naomi_flashrom.h"
// Linux and Android: posix_fallocate, sync_file_range
#if defined(__linux__) || defined(__ANDROID__)
#define NAOMI_ROM_CACHE 1
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <sys/time.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <sys/file.h>
#include <cerrno>
#include <algorithm>
#if defined(__ANDROID__)
// bionic declares sync_file_range only from API 26 on, and the RetroArch core is built for API 24.
// The system call is in every Android kernel: call it directly. The flags are the kernel's own values.
#include <sys/syscall.h>
#ifndef SYNC_FILE_RANGE_WAIT_BEFORE
#define SYNC_FILE_RANGE_WAIT_BEFORE 1
#define SYNC_FILE_RANGE_WRITE 2
#define SYNC_FILE_RANGE_WAIT_AFTER 4
#endif
#endif
#endif
#include "touchscreen.h"
#include "printer.h"
#include "oslib/storage.h"
#include "network/alienfnt_modem.h"
#include "netdimm.h"
#include "systemsp.h"
#include "hopper.h"
#include "midiffb.h"
#include "oslib/i18n.h"

using namespace i18n;

Cartridge *CurrentCartridge;
bool bios_loaded = false;

InputDescriptors *NaomiGameInputs;
u8 *naomi_default_eeprom;

bool atomiswaveForceFeedback;

static bool loadBios(const char *biosName, Archive *child_archive, Archive *parent_archive, int region)
{
	int biosid = 0;
	for (; BIOS[biosid].name != nullptr; biosid++)
		if (!stricmp(BIOS[biosid].name, biosName))
			break;
	if (BIOS[biosid].name == nullptr)
	{
		WARN_LOG(NAOMI, "Unknown BIOS %s", biosName);
		return false;
	}

	const BIOS_t *bios = &BIOS[biosid];

	std::string arch_name(bios->filename != nullptr ? bios->filename : biosName);
	std::string path = hostfs::findNaomiBios(arch_name + ".zip");
	if (path.empty())
		path = hostfs::findNaomiBios(arch_name + ".7z");

	DEBUG_LOG(NAOMI, "Loading BIOS from %s", path.c_str());
	std::unique_ptr<Archive> bios_archive(OpenArchive(path));

	bool found_region = false;
	u8 *biosData = nvmem::getBiosData();
	MD5Sum md5;

	for (int romid = 0; bios->blobs[romid].filename != nullptr; romid++)
	{
		if (region != -1 && bios->blobs[romid].region != (u32)region)
			continue;

		std::unique_ptr<ArchiveFile> file;
		// Find by CRC
		if (child_archive != nullptr)
			file.reset(child_archive->OpenFileByCrc(bios->blobs[romid].crc));
		if (!file && parent_archive != nullptr)
			file.reset(parent_archive->OpenFileByCrc(bios->blobs[romid].crc));
		if (!file && bios_archive != nullptr)
			file.reset(bios_archive->OpenFileByCrc(bios->blobs[romid].crc));
		// Fallback to find by filename
		if (!file && child_archive != nullptr)
			file.reset(child_archive->OpenFile(bios->blobs[romid].filename));
		if (!file && parent_archive != nullptr)
			file.reset(parent_archive->OpenFile(bios->blobs[romid].filename));
		if (!file && bios_archive != nullptr)
			file.reset(bios_archive->OpenFile(bios->blobs[romid].filename));
		if (!file) {
			WARN_LOG(NAOMI, "%s: Cannot open %s", biosName, bios->blobs[romid].filename);
			continue;
		}
		switch (bios->blobs[romid].blob_type)
		{
		case Normal:
			if (!found_region)
			{
				verify(bios->blobs[romid].offset + bios->blobs[romid].length <= BIOS_SIZE);
				u32 read = file->Read(biosData + bios->blobs[romid].offset, bios->blobs[romid].length);
				if (config::GGPOEnable)
					md5.add(biosData + bios->blobs[romid].offset, bios->blobs[romid].length);
				DEBUG_LOG(NAOMI, "Mapped %s: %x bytes at %07x", bios->blobs[romid].filename, read, bios->blobs[romid].offset);
				found_region = true;
				if (region == -1)
					config::Region.override(bios->blobs[romid].region);
			}
			break;
		case EepromBE16:
			{
				// FIXME memory leak
				naomi_default_eeprom = (u8 *)malloc(bios->blobs[romid].length);
				if (naomi_default_eeprom == nullptr)
					throw NaomiCartException(Ts("Memory allocation failed"));

				u32 read = file->Read(naomi_default_eeprom, bios->blobs[romid].length);
				for (unsigned i = 0; i < bios->blobs[romid].length; i += 2)
					std::swap(naomi_default_eeprom[i], naomi_default_eeprom[i + 1]);
				if (config::GGPOEnable)
					md5.add(naomi_default_eeprom, bios->blobs[romid].length);
				DEBUG_LOG(NAOMI, "Loaded %s: %x bytes default eeprom", bios->blobs[romid].filename, read);
			}
			break;
		default:
			die("Unsupported BIOS blob type");
			break;
		}
	}

	if (config::GGPOEnable)
		md5.getDigest(settings.network.md5.bios);

	return found_region;
}

static const Game *FindGame(const char *filename)
{
	std::string gameName = get_file_basename(filename);
	size_t folder_pos = get_last_slash_pos(gameName);	// Only for standard path
	if (folder_pos != std::string::npos)
		gameName = gameName.substr(folder_pos + 1);

	for (int i = 0; Games[i].name != nullptr; i++)
		if (gameName == Games[i].name)
			return &Games[i];

	return nullptr;
}

void naomi_cart_LoadBios(const char *filename)
{
	const Game *game = FindGame(filename);
	if (game == nullptr)
	{
		if (settings.naomi.slave)
		{
			if (!loadBios(filename, nullptr, nullptr, config::Region))
				throw NaomiCartException(strprintf(T("Error: cannot load BIOS %s"), filename));
			bios_loaded = true;
		}
		return;
	}

	// Open archive and parent archive if any
	std::unique_ptr<Archive> archive(OpenArchive(filename));

	std::unique_ptr<Archive> parent_archive;
	if (game->parent_name != nullptr)
	{
		try {
			std::string parentPath = hostfs::storage().getParentPath(filename);
			parentPath = hostfs::storage().getSubPath(parentPath, game->parent_name);
			parent_archive.reset(OpenArchive(parentPath));
		} catch (const FlycastException& e) {
		}
	}

	const char *bios = "naomi";
	if (game->bios != nullptr)
		bios = game->bios;
	if (!loadBios(bios, archive.get(), parent_archive.get(), config::Region))
	{
		WARN_LOG(NAOMI, "Warning: Region %d bios not found in %s", (int)config::Region, bios);
		if (!loadBios(bios, archive.get(), parent_archive.get(), -1))
		{
			// If a specific BIOS is needed for this game, fail.
			if (game->bios != nullptr || !bios_loaded)
				throw NaomiCartException(strprintf(T("Error: cannot load BIOS %s"), game->bios != nullptr ? game->bios : "naomi.zip"));

			// otherwise use the default BIOS
		}
	}
	bios_loaded = true;
}

std::string naomiRomCacheDir;

namespace {
// A mapping prepared by RomCache that the next Cartridge of the same size adopts instead of malloc.
struct PendingRomMapping {
	u8 *ptr = nullptr;
	u32 size = 0;
	bool fill = false;	// a new cache file: fill with 0xFF like malloc'ed ROMs
} pendingRomMapping;
}

#ifdef NAOMI_ROM_CACHE
// The unpacked cartridge ROM kept in a file and mapped privately: its pages are file-backed, so under memory
// pressure the kernel drops and re-reads them instead of swapping them or killing the game (Melty Blood's
// 384 MB ROM got the foreground emulator killed on 1 GB consoles), and later launches skip the unzip.
// Only for carts whose ROM the emulation never writes (M1, M2, M4, Atomiswave).
class RomCache
{
public:
	bool hit = false;

	// the cartridge took the prepared mapping (its size matched)
	bool adopted() const {
		return ptr != nullptr && pendingRomMapping.ptr != ptr;
	}

	~RomCache()
	{
		if (pendingRomMapping.ptr != nullptr && pendingRomMapping.ptr == ptr)
		{
			// never adopted by a cartridge
			munmap(ptr, size);
			pendingRomMapping = {};
		}
		if (fd >= 0)
		{
			close(fd);
			unlink(tmpPath.c_str());
		}
	}

	void open(const Game *game, Archive *archive, Archive *parent)
	{
		size = game->size;
		dir = naomiRomCacheDir.empty() ? get_writable_data_path("rom-cache/") : naomiRomCacheDir;
		if (dir.empty())
			return;
		if (dir.back() != '/')
			dir += '/';
		if (!file_exists(dir) && !make_directory(dir) && !file_exists(dir))
		{
			WARN_LOG(NAOMI, "ROM cache: cannot create %s", dir.c_str());
			return;
		}
		// Use the directories of the actual archives (including extension-resolved
		// parents). Libretro storage has no mtime and replacement sets can be the same size.
		const std::string childHash = archive ? archive->directoryHash() : "-";
		const std::string parentHash = parent ? parent->directoryHash() : "-";
		if (childHash.empty() || parentHash.empty())
			return;
		key = "flycast naomi rom cache 2\n" + std::string(game->name) + "\n" + std::to_string(size) + "\n"
				+ blobDigest(game) + "\n" + childHash + "\n" + parentHash + "\n";
		binPath = dir + game->name + ".rom";
		const u64 bytes = size + key.size();
		const u64 reservation = (bytes + pageSize - 1) & ~(u64)(pageSize - 1);

		// Pin one inode for both the trailer check and the private mapping. Eviction or
		// replacement by another process is harmless after open.
		int rfd = ::open(binPath.c_str(), O_RDONLY | O_CLOEXEC);
		if (rfd >= 0)
		{
			struct stat st;
			std::string trailer(key.size(), 0);
			if (fstat(rfd, &st) == 0 && (u64)st.st_size == bytes
					&& pread(rfd, trailer.data(), trailer.size(), size) == (ssize_t)trailer.size() && trailer == key)
			{
				void *p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE, rfd, 0);
				if (p != MAP_FAILED)
				{
					futimens(rfd, nullptr);
					close(rfd);
					ptr = (u8 *)p;
					hit = true;
					pendingRomMapping = { ptr, size, false };
					NOTICE_LOG(NAOMI, "ROM cache: mapped %s", binPath.c_str());
					return;
				}
			}
			close(rfd);
		}
		// Serialize accounting, reservation and rename, but not decompression or sync.
		auto lock = lockDirectory();
		if (!lock || !prune(lock.get(), reservation))
			return;
		struct statvfs vfs;
		if (statvfs(dir.c_str(), &vfs) != 0)
			return;
		u64 avail = (u64)vfs.f_bavail * vfs.f_frsize;
		// leave 1 GB free (Android calls storage low below 5 % or 500 MB)
		if (avail < reservation + 1_GB)
		{
			NOTICE_LOG(NAOMI, "ROM cache: not enough free space in %s (%llu MB free)", dir.c_str(), (unsigned long long)(avail >> 20));
			return;
		}
		static int counter;
		tmpPath = binPath + "." + std::to_string(getpid()) + "." + std::to_string(++counter) + ".tmp";
		fd = ::open(tmpPath.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
		if (fd < 0)
			return;
		// Fill anonymous pages, then replace completed ranges with clean private
		// mappings. A failed disk write must return an error, never fault a shared store.
		void *p = MAP_FAILED;
		if (flock(fd, LOCK_EX) == 0 && posix_fallocate(fd, 0, bytes) == 0)
			p = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
		lock.reset();
		if (p == MAP_FAILED)
		{
			WARN_LOG(NAOMI, "ROM cache: cannot prepare %s", tmpPath.c_str());
			close(fd);
			fd = -1;
			unlink(tmpPath.c_str());
			return;
		}
		ptr = (u8 *)p;
		pendingRomMapping = { ptr, size, false };
		fillGaps(game);
		NOTICE_LOG(NAOMI, "ROM cache: building %s", binPath.c_str());
	}

	// A blob is in the new cache file: start writing it out, and every 32 MB wait for what was started. Dirty
	// pages of the file cannot be reclaimed before they are written, so this keeps them few: writing a whole cart
	// at once stalled the console's storage and memory (the first launch of NGBC took 11 s to show a frame).
	// The cache cannot be written (a failing card, a full quota) or its source is damaged: stop caching, keep
	// loading. Ranges already written are mapped from the file, the rest stays in memory, as without a cache.
	void abandon(const char *why)
	{
		if (fd < 0)
			return;
		WARN_LOG(NAOMI, "ROM cache: not saved, %s", why);
		close(fd);
		fd = -1;
		unlink(tmpPath.c_str());
	}

	void written(u32 offset, u32 len)
	{
		if (fd < 0)
			return;
		if (pwrite(fd, ptr + offset, len, offset) != (ssize_t)len)
			return abandon("write error");
		// Only replace whole pages. Adjacent partial pages may still contain
		// another blob's data. Do not retain an anonymous copy of the cart.
		const u32 start = (offset + pageSize - 1) & ~(pageSize - 1);
		const u32 end = (offset + len) & ~(pageSize - 1);
		// a failed MAP_FIXED leaves the anonymous pages, which hold the same bytes
		if (start < end && mmap(ptr + start, end - start, PROT_READ | PROT_WRITE,
				MAP_PRIVATE | MAP_FIXED, fd, start) == MAP_FAILED)
			return abandon("remap error");
		syncRange(offset, len, SYNC_FILE_RANGE_WRITE);
		inflight += len;
		if (inflight >= 32_MB)
		{
			syncRange(0, 0, SYNC_FILE_RANGE_WAIT_BEFORE | SYNC_FILE_RANGE_WRITE | SYNC_FILE_RANGE_WAIT_AFTER);
			inflight = 0;
		}
	}

	void syncRange(u64 offset, u64 len, unsigned flags)
	{
		int result = 0;
#if defined(__ANDROID__)
		// Only a writeback hint, so a 32-bit build without this call number simply skips it
#if defined(__NR_sync_file_range)
		result = syscall(__NR_sync_file_range, fd, (off64_t)offset, (off64_t)len, flags);
#endif
#elif defined(SYNC_FILE_RANGE_WRITE)
		result = sync_file_range(fd, offset, len, flags);
#endif
		// Unsupported hints are harmless, but a wait may consume a writeback
		// error which a later fdatasync would no longer report.
		if (result < 0 && (errno == EIO || errno == ENOSPC || errno == EDQUOT))
			abandon("writeback error");
	}

	void finish()
	{
		if (fd < 0 || !adopted())
			return;
		// Sync the last batch before handing the mapped bytes to the game.
		// One rename publishes both data and identity. No worker survives unload.
		if (pwrite(fd, key.data(), key.size(), size) != (ssize_t)key.size() || fdatasync(fd) != 0)
			return abandon("sync error");
		auto lock = lockDirectory();
		if (lock && rename(tmpPath.c_str(), binPath.c_str()) == 0)
		{
			close(fd);
			fd = -1;
			NOTICE_LOG(NAOMI, "ROM cache: saved %s", binPath.c_str());
		}
		else
			abandon("rename error");
	}

private:
	std::string dir, binPath, tmpPath, key;
	int fd = -1;
	const u32 pageSize = getpagesize();
	u8 *ptr = nullptr;
	u32 size = 0;
	u64 inflight = 0;

	// 0xFF everywhere (as the malloc'ed ROM's memset) except where a Normal blob is read in whole later, so the
	// new file is not written twice. Not skipped: interleaved blobs (every other word), and a Normal blob that an
	// earlier Copy reads from (it reads the 0xFF there).
	void fillGaps(const Game *game)
	{
		auto fill = [this](u32 offset, u32 len) {
			while (len)
			{
				u32 n = std::min<u32>(len, 4_MB);
				memset(ptr + offset, 0xFF, n);
				written(offset, n);
				offset += n;
				len -= n;
			}
		};
		std::vector<std::pair<u32, u32>> covered;
		for (int i = 0; game->blobs[i].filename != nullptr; i++)
		{
			const auto& b = game->blobs[i];
			if (b.blob_type != Normal || b.offset >= size)
				continue;
			const u64 end = std::min<u64>((u64)b.offset + b.length, size);
			bool readBefore = false;
			for (int j = 0; j < i; j++)
			{
				const auto& c = game->blobs[j];
				if (c.blob_type == Copy && c.src_offset < end && (u64)c.src_offset + c.length > b.offset)
					readBefore = true;
			}
			if (!readBefore)
				covered.emplace_back(b.offset, (u32)end);
		}
		std::sort(covered.begin(), covered.end());
		u32 pos = 0;
		for (const auto& [start, end] : covered)
		{
			if (start > pos)
				fill(pos, start - pos);
			pos = std::max(pos, end);
		}
		if (pos < size)
			fill(pos, size - pos);
	}

	static constexpr u64 CacheLimit = 2_GB;

	static std::string blobDigest(const Game *game)
	{
		u64 h = 1469598103934665603ull;
		auto mix = [&h](u64 v) { h = (h ^ v) * 1099511628211ull; };
		for (int i = 0; game->blobs[i].filename != nullptr; i++)
		{
			const auto& b = game->blobs[i];
			for (const char *p = b.filename; *p; p++)
				mix((u8)*p);
			mix(0);
			mix(b.blob_type); mix(b.offset); mix(b.length); mix(b.crc); mix(b.src_offset);
		}
		return std::to_string(h);
	}

	using Directory = std::unique_ptr<DIR, int (*)(DIR *)>;
	Directory lockDirectory()
	{
		Directory d(opendir(dir.c_str()), closedir);
		if (d && flock(dirfd(d.get()), LOCK_EX) != 0)
			d.reset();
		return d;
	}

	bool prune(DIR *d, u64 newSize)
	{
		struct Entry { std::string rom; time_t used; u64 size; };
		std::vector<Entry> roms;
		u64 total = 0;
		while (dirent *e = readdir(d))
		{
			std::string name = e->d_name;
			std::string full = dir + name;
			struct stat st;
			if (stat(full.c_str(), &st) != 0 || !S_ISREG(st.st_mode))
				continue;
			const u64 bytes = std::max<u64>(st.st_size, (u64)st.st_blocks * 512);
			if (name.size() > 4 && name.compare(name.size() - 4, 4, ".tmp") == 0)
			{
				// The builder holds this lock until rename or exit. PID reuse
				// and Android's /proc visibility cannot distinguish live builds.
				int tfd = ::open(full.c_str(), O_RDONLY | O_CLOEXEC);
				if (tfd < 0 || flock(tfd, LOCK_EX | LOCK_NB) != 0 || unlink(full.c_str()) != 0)
					total += bytes;
				if (tfd >= 0)
					close(tfd);
			}
			else if (name.size() > 4 && name.compare(name.size() - 4, 4, ".rom") == 0)
			{
				roms.push_back({ full, st.st_mtime, bytes });
				total += bytes;
			}
			else if (name.size() > 8 && name.compare(name.size() - 8, 8, ".rom.key") == 0)
				unlink(full.c_str()); // version 1
		}
		std::sort(roms.begin(), roms.end(), [](const Entry& a, const Entry& b) { return a.used < b.used; });
		for (const Entry& e : roms)
		{
			if (total + newSize <= CacheLimit)
				break;
			INFO_LOG(NAOMI, "ROM cache: removing %s", e.rom.c_str());
			if (unlink(e.rom.c_str()) == 0)
				total -= e.size;
		}
		return total + newSize <= CacheLimit;
	}
};
#endif

static void loadMameRom(const std::string& path, const std::string& fileName, LoadProgress *progress)
{
	const Game *game = FindGame(fileName.c_str());
	if (game == nullptr)
		throw NaomiCartException(Ts("Unknown game"));

	// Open archive and parent archive if any
	std::unique_ptr<Archive> archive(OpenArchive(path));
	if (archive != NULL)
		INFO_LOG(NAOMI, "Opened %s", path.c_str());

	std::unique_ptr<Archive> parent_archive;
	std::string parentPath;
	if (game->parent_name != nullptr)
	{
		try {
			parentPath = hostfs::storage().getParentPath(path);
			parentPath = hostfs::storage().getSubPath(parentPath, game->parent_name);
			parent_archive.reset(OpenArchive(parentPath));
		} catch (const FlycastException& e) {
		}
		if (parent_archive != nullptr)
			INFO_LOG(NAOMI, "Opened %s", game->parent_name);
		else
			WARN_LOG(NAOMI, "Parent not found: %s", game->parent_name);

	}

	if (archive == nullptr && parent_archive == nullptr)
	{
		if (game->parent_name != nullptr)
			throw NaomiCartException(strprintf(T("Cannot open %s or %s"), fileName.c_str(), game->parent_name));
		else
			throw NaomiCartException(strprintf(T("Cannot open %s"), fileName.c_str()));
	}

	// Load the BIOS
	naomi_cart_LoadBios(fileName.c_str());

	// Now load the cartridge data
	bool romCached = false;
#ifdef NAOMI_ROM_CACHE
	RomCache romCache;
	if (config::NaomiRomCache && !config::GGPOEnable
			&& (game->cart_type == M1 || game->cart_type == M2 || game->cart_type == AW
				|| (game->cart_type == M4 && (game->bios == nullptr || strcmp(game->bios, "segasp") != 0))))
		romCache.open(game, archive.get(), parent_archive.get());
#endif
	try {
		switch (game->cart_type)
		{
		case M1:
			CurrentCartridge = new M1Cartridge(game->size);
			break;
		case M2:
			CurrentCartridge = new M2Cartridge(game->size);
			break;
		case M4:
			if (game->bios != nullptr && !strcmp(game->bios, "segasp"))
			{
				systemsp::SystemSpCart *spcart = new systemsp::SystemSpCart(game->size);
				if (game->gdrom_name != nullptr)
					spcart->setMediaName(game->gdrom_name, game->parent_name);
				CurrentCartridge = spcart;
			}
			else {
				CurrentCartridge = new M4Cartridge(game->size);
			}
			break;
		case AW:
			CurrentCartridge = new AWCartridge(game->size);
			break;
		case GD:
			{
				GDCartridge *gdcart;
				if (strncmp(game->name, "vf4", 3) == 0
						|| strcmp(game->name, "mj1") == 0
						|| strncmp(game->name, "wccf", 4) == 0)
					gdcart = new NetDimm(game->size);
				else
					gdcart = new GDCartridge(game->size);
				gdcart->SetGDRomName(game->gdrom_name, game->parent_name);
				CurrentCartridge = gdcart;
			}
			break;
		default:
			die("Unsupported cartridge type\n");
			break;
		}
#ifdef NAOMI_ROM_CACHE
		romCached = romCache.hit && romCache.adopted();
#endif
		CurrentCartridge->SetKey(game->key);
		NaomiGameInputs = game->inputs;
		CurrentCartridge->game = game;

		MD5Sum md5;

		int romCount = 0;
		while (game->blobs[romCount].filename != nullptr)
			romCount++;
		for (int romid = 0; romid < romCount; romid++)
		{
			if (progress != nullptr)
			{
				if (progress->cancelled)
					throw LoadCancelledException();
				if (game->cart_type != GD)
				{
					static std::string label;
					label = "ROM " + std::to_string(romid + 1);
					progress->label = label.c_str();
					progress->progress = (float)(romid + 1) / romCount;
				}
			}

			u32 len = game->blobs[romid].length;

			if (romCached && (game->blobs[romid].blob_type == Normal || game->blobs[romid].blob_type == InterleavedWord
					|| game->blobs[romid].blob_type == Copy))
				// already in the cached ROM
				continue;

			if (game->blobs[romid].blob_type == Copy)
			{
				u8 *dst = (u8 *)CurrentCartridge->GetPtr(game->blobs[romid].offset, len);
				u8 *src = (u8 *)CurrentCartridge->GetPtr(game->blobs[romid].src_offset, len);
				if (dst == nullptr || src == nullptr)
					throw NaomiCartException(Ts("Invalid ROM"));
				memcpy(dst, src, game->blobs[romid].length);
#ifdef NAOMI_ROM_CACHE
				romCache.written(game->blobs[romid].offset, len);
#endif
				DEBUG_LOG(NAOMI, "Copied: %x bytes from %07x to %07x", game->blobs[romid].length, game->blobs[romid].src_offset, game->blobs[romid].offset);
			}
			else
			{
				std::unique_ptr<ArchiveFile> file;
				// Find by CRC
				if (archive != NULL)
					file.reset(archive->OpenFileByCrc(game->blobs[romid].crc));
				if (!file && parent_archive != NULL)
					file.reset(parent_archive->OpenFileByCrc(game->blobs[romid].crc));
				// Fallback to find by filename
				if (!file && archive != NULL)
					file.reset(archive->OpenFile(game->blobs[romid].filename));
				if (!file && parent_archive != NULL)
					file.reset(parent_archive->OpenFile(game->blobs[romid].filename));
				if (!file) {
					WARN_LOG(NAOMI, "%s: Cannot open %s", fileName.c_str(), game->blobs[romid].filename);
					if (game->blobs[romid].blob_type != Eeprom)
						// Default eeprom file is optional
						throw NaomiCartException(strprintf(T("Cannot find %s"), game->blobs[romid].filename));
					else
						continue;
				}
				auto readBlob = [&](u8 *dst) {
					const u32 n = file->Read(dst, len);
					if (n != std::min<size_t>(len, file->length()))
						throw NaomiCartException(strprintf(T("Invalid ROM: cannot read %s"), game->blobs[romid].filename));
					// A damaged archive member loads as it always did, but is never cached.
					if (n == file->length() && !file->checkEnd())
					{
						WARN_LOG(NAOMI, "%s: checksum error in the archive", game->blobs[romid].filename);
#ifdef NAOMI_ROM_CACHE
						romCache.abandon("checksum error");
#endif
					}
					if (n < len)
						memset(dst + n, 0xFF, len - n);
					return n;
				};
				switch (game->blobs[romid].blob_type)
				{
					case Normal:
						{
							u8 *dst = (u8 *)CurrentCartridge->GetPtr(game->blobs[romid].offset, len);
							if (dst == nullptr)
								throw NaomiCartException(strprintf(T("Invalid ROM: truncated %s"), game->blobs[romid].filename));
							u32 read = readBlob(dst);
#ifdef NAOMI_ROM_CACHE
							romCache.written(game->blobs[romid].offset, len);
#endif
							if (config::GGPOEnable)
								md5.add(dst, game->blobs[romid].length);
							DEBUG_LOG(NAOMI, "Mapped %s: %x bytes at %07x", game->blobs[romid].filename, read, game->blobs[romid].offset);
						}
						break;

					case InterleavedWord:
						{
							std::unique_ptr<u8[]> buf(new (std::nothrow) u8[len]);
							if (!buf)
								throw NaomiCartException(Ts("Memory allocation failed"));
							u32 read = readBlob(buf.get());
							u32 span = len * 2 - 2;
							u16 *to = (u16 *)CurrentCartridge->GetPtr(game->blobs[romid].offset, span);
							if (to == nullptr)
								throw NaomiCartException(strprintf(T("Invalid ROM: truncated %s"), game->blobs[romid].filename));
							u16 *from = (u16 *)buf.get();
							for (int i = game->blobs[romid].length / 2; --i >= 0; to++)
								*to++ = *from++;
#ifdef NAOMI_ROM_CACHE
							romCache.written(game->blobs[romid].offset, span);
#endif
							if (config::GGPOEnable)
								md5.add((u8*)CurrentCartridge->GetPtr(game->blobs[romid].offset, len), game->blobs[romid].length);
							DEBUG_LOG(NAOMI, "Mapped %s: %x bytes (interleaved word) at %07x", game->blobs[romid].filename, read, game->blobs[romid].offset);
						}
						break;

					case Key:
						{
							u8 *buf = (u8 *)malloc(game->blobs[romid].length);
							if (buf == nullptr)
								throw NaomiCartException(Ts("Memory allocation failed"));

							u32 read = file->Read(buf, game->blobs[romid].length);
							CurrentCartridge->SetKeyData(buf);
							if (config::GGPOEnable)
								md5.add(buf, game->blobs[romid].length);
							DEBUG_LOG(NAOMI, "Loaded %s: %x bytes cart key", game->blobs[romid].filename, read);
						}
						break;

					case Eeprom:
						{
							if (game->blobs[romid].length == 0x84)
							{
								// on-cart X76F100 security eeprom
								u8 data[0x84];
								u32 read = file->Read(data, sizeof(data));
								if (config::GGPOEnable)
									md5.add(data, sizeof(data));
								setGameSerialId(data);
								DEBUG_LOG(NAOMI, "Loaded %s: %x bytes rom serial eeprom", game->blobs[romid].filename, read);
							}
							else
							{
								naomi_default_eeprom = (u8 *)malloc(game->blobs[romid].length);
								if (naomi_default_eeprom == nullptr)
									throw NaomiCartException(Ts("Memory allocation failed"));

								u32 read = file->Read(naomi_default_eeprom, game->blobs[romid].length);
								if (config::GGPOEnable)
									md5.add(naomi_default_eeprom, game->blobs[romid].length);
								DEBUG_LOG(NAOMI, "Loaded %s: %x bytes default eeprom", game->blobs[romid].filename, read);
							}
						}
						break;

					default:
						die("Unknown blob type\n");
						break;
				}
			}
		}
		if (naomi_default_eeprom == NULL && game->eeprom_dump != NULL)
			naomi_default_eeprom = game->eeprom_dump;
		if (game->rotation_flag == ROT270)
			config::Rotate90.override(true);

#ifdef NAOMI_ROM_CACHE
		romCache.finish();
#endif
		std::vector<u8> gdromDigest;
		CurrentCartridge->Init(progress, config::GGPOEnable ? &gdromDigest : nullptr);

		if (config::GGPOEnable)
		{
			if (game->cart_type == GD)
			{
				std::vector<u8> romMD5 = md5.getDigest();
				md5 = MD5Sum().add(romMD5).add(gdromDigest);
			}
			md5.getDigest(settings.network.md5.game);
		}
		// Default game name if ROM boot id isn't found
		settings.content.gameId = game->name;

	} catch (...) {
		delete CurrentCartridge;
		CurrentCartridge = NULL;
		throw;
	}
}

static void loadDecryptedRom(const std::string& path, const std::string& fileName, LoadProgress *progress)
{
	// Try to load BIOS from naomi.zip
	if (!loadBios("naomi", NULL, NULL, config::Region))
	{
		WARN_LOG(NAOMI, "Warning: Region %d bios not found in naomi.zip", config::Region.get());
		if (!loadBios("naomi", NULL, NULL, -1))
		{
			if (!bios_loaded)
				throw FlycastException(Ts("Error: cannot load BIOS from naomi.zip"));
		}
	}

	std::string folder;
	std::vector<std::string> files;
	std::vector<u32> fstart;
	std::vector<u32> fsize;
	u32 romSize = 0;

	std::string extension = get_file_extension(fileName);
	if (extension == "lst")
	{
		// LST file
		hostfs::File *fl = hostfs::storage().openFile(path, "r");
		if (!fl)
			throw FlycastException(strprintf(T("Error: can't open %s"), path.c_str()));
		folder = hostfs::storage().getParentPath(path);

		char t[512];
		char* line = fl->gets(t, sizeof(t));
		if (!line)
		{
			delete fl;
			throw FlycastException(Ts("Error: Invalid LST file"));
		}

		char* eon = strstr(line, "\n");
		if (!eon)
			DEBUG_LOG(NAOMI, "+Loading naomi rom that has no name");
		else
		{
			*eon = 0;
			DEBUG_LOG(NAOMI, "+Loading naomi rom : %s", line);
		}

		line = fl->gets(t, sizeof(t));
		if (!line)
		{
			delete fl;
			throw FlycastException(Ts("Error: Invalid LST file"));
		}

		while (line)
		{
			char filename[512];
			u32 addr, sz;
			if (sscanf(line, "\"%[^\"]\",%x,%x", filename, &addr, &sz) == 3)
			{
				files.emplace_back(filename);
				fstart.push_back(addr);
				fsize.push_back(sz);
				romSize = std::max(romSize, (addr + sz));
			}
			else if (line[0] != 0 && line[0] != '\n' && line[0] != '\r')
				WARN_LOG(NAOMI, "Warning: invalid line in .lst file: %s", line);

			line = fl->gets(t, sizeof(t));
		}
		delete fl;
	}
	else
	{
		// BIN loading
		hostfs::File* fp = hostfs::storage().openFile(path, "rb");
		if (fp == nullptr)
			throw FlycastException(strprintf(T("Error: can't open %s"), path.c_str()));

		fp->seek(0, SEEK_END);
		u32 file_size = (u32)fp->tell();
		delete fp;
		files.emplace_back(path);
		fstart.push_back(0);
		fsize.push_back(file_size);
		romSize = file_size;
	}

	INFO_LOG(NAOMI, "+%zd romfiles, %.2f MB set address space", files.size(), romSize / 1024.f / 1024.f);
	if (romSize == 0)
		throw FlycastException(Ts("Invalid empty ROM"));

	MD5Sum md5;

	// Allocate space for the rom
	u8 *romBase = (u8 *)malloc(romSize);
	if (romBase == nullptr)
		throw FlycastException(Ts("Out of memory"));

	bool load_error = false;

	for (size_t i = 0; i<files.size(); i++)
	{
		hostfs::File *fp = nullptr;

		if (files[i] != "null")
		{
			std::string filePath;
			if (folder.empty())
				filePath = files[i];
			else
				filePath = hostfs::storage().getSubPath(folder, files[i]);

			fp = hostfs::storage().openFile(filePath, "rb");
			if (fp == nullptr)
			{
				ERROR_LOG(NAOMI, "Unable to open file %s: error %d", filePath.c_str(), errno);
				load_error = true;
				break;
			}
		}
		u8* romDest = romBase + fstart[i];

		if (fp == nullptr)
		{
			//printf("-Reserving ram at 0x%08X, size 0x%08X\n", fstart[i], fsize[i]);
			memset(romDest, -1, fsize[i]);
		}
		else
		{
			//printf("-Mapping \"%s\" at 0x%08X, size 0x%08X\n", files[i].c_str(), fstart[i], fsize[i]);
			bool mapped = fp->read(romDest, 1, fsize[i]) == fsize[i];
			if (config::GGPOEnable)
				md5.add(fp);
			delete fp;
			if (!mapped)
			{
				ERROR_LOG(NAOMI, "Unable to read file %s @ %08x size %x", files[i].c_str(),
						fstart[i], fsize[i]);
				load_error = true;
				break;
			}
		}
	}

	if (load_error)
	{
		free(romBase);
		throw FlycastException(Ts("Error: Failed to load BIN/DAT file"));
	}
	if (config::GGPOEnable)
		md5.getDigest(settings.network.md5.game);

	DEBUG_LOG(NAOMI, "Legacy ROM loaded successfully");

	CurrentCartridge = new DecryptedCartridge(romBase, romSize);
}

void naomi_cart_LoadRom(const std::string& path, const std::string& fileName, LoadProgress *progress)
{
	naomi_cart_Close();

	if (settings.naomi.slave)
	{
		// Normal slaves only get the BIOS name, while derby gets the rom path, which has a .zip or .7z extension.
		// Not a very robust test though
		if (path.find('.') == path.npos)
		{
			CurrentCartridge = new NaomiCartridge(0);
#ifndef LIBRETRO
			settings.content.gameId = config::loadStr("naomi", "gameId", "");
#endif
			return;
		}
	}
	std::string extension = get_file_extension(fileName);

	if (extension == "zip" || extension == "7z")
		loadMameRom(path, fileName, progress);
	else
		loadDecryptedRom(path, fileName, progress);

	atomiswaveForceFeedback = false;
	RomBootID bootId;
	if (CurrentCartridge->GetBootId(&bootId)
			&& (!memcmp(bootId.boardName, "NAOMI", 5)
					|| !memcmp(bootId.boardName, "Naomi2", 6)
					|| !memcmp(bootId.boardName, "SYSTEM_X_APP", 12) // Atomiswave
					|| !memcmp(bootId.boardName, "SystemSP", 8)))	 // System SP
	{
		bool systemSP = memcmp(bootId.boardName, "SystemSP", 8) == 0;
		std::string gameId = trim_trailing_ws(std::string(bootId.gameTitle[systemSP ? 1 : 0], &bootId.gameTitle[systemSP ? 1 : 0][32]));
		std::string romName;
		if (CurrentCartridge->game != nullptr) {
			romName = CurrentCartridge->game->name;
			settings.content.title = CurrentCartridge->game->description;
		}
		if (gameId == "SAMPLE GAME MAX LONG NAME-")
		{
			// Use better game names
			if (romName == "sgdrvsim")
				gameId = "SEGA DRIVING SIMULATOR";
			else if (romName == "dragntr")
				gameId = "DRAGON TREASURE";
			else if (romName == "dragntr2")
				gameId = "DRAGON TREASURE 2";
			else if (romName == "dragntr3")
				gameId = "DRAGON TREASURE 3";
		}
		if (!gameId.empty())
			settings.content.gameId = gameId;
		NOTICE_LOG(NAOMI, "NAOMI GAME ID [%s] region %x players %x vertical %x", settings.content.gameId.c_str(), (u8)bootId.country, bootId.cabinet, bootId.vertical);

		if (gameId == "INITIAL D"
				|| gameId == "INITIAL D Ver.2"
				|| gameId == "INITIAL D Ver.3"
				|| gameId == "INITIAL D CYCRAFT")
		{
			card_reader::initdInit();
			midiffb::init();
		}
		else if (gameId == "MAXIMUM SPEED" || gameId == "FASTER THAN SPEED")
		{
			atomiswaveForceFeedback = true;
		}
		else if (gameId == "THE KING OF ROUTE66"
				|| gameId == "CLUB KART IN JAPAN"
				|| gameId == "SEGA DRIVING SIMULATOR")
		{
			if (settings.naomi.drivingSimSlave == 0)
				midiffb::init();
			if (romName == "clubkrt" || romName == "clubkrto"
					|| romName == "clubkrta" || romName == "clubkrtc")
				card_reader::clubkInit();
		}
		else if (gameId == "POKASUKA GHOST (JAPANESE)"	// Manic Panic Ghosts
				|| gameId == "TOUCH DE ZUNO (JAPAN)")
		{
			touchscreen::init();
		}
		else if (gameId.substr(0, 8) == "MKG TKOB"
				|| gameId.substr(0, 9) == "MUSHIKING"
				|| gameId == "MUSHIUSA '04 1ST VER0.900-"
				|| gameId.substr(0, 13) == "DINOSAUR KING"
				|| gameId == "INW PUPPY 2008 VER1.001"	// SystemSP isshoni
				|| gameId.substr(0, 14) == "LOVE AND BERRY"
				|| gameId == "BTR 2K9 VER 1.004")		// SystemSP Battle Racer
		{
			card_reader::barcodeInit();
		}
		else if (gameId == "ALIEN FRONT")
		{
			serialModemInit();
		}
		if (gameId == " TOUCH DE UNOH -------------"
			|| gameId == " TOUCH DE UNOH 2 -----------"
			|| (gameId == "F355 CHALLENGE JAPAN" && (config::MultiboardSlaves == 2 || romName == "f355"))
			|| gameId == "MIRAI YOSOU STUDIO")
		{
			printer::init();
		}
		if (romName == "clubkprz" || romName.substr(0, 7) == "clubkpz"
			|| romName.substr(0, 7) == "shootpl"
			|| gameId == "KICK '4' CASH")
		{
			hopper::init();
		}
		Naomi_setDmaDelay();

#ifdef NAOMI_MULTIBOARD
		// Not a multiboard game but needs the same desktop environment
		if (gameId == "SEGA DRIVING SIMULATOR")
		{
			initDriveSimSerialPipe();

			config::NetworkEnable.override(true);
			config::ActAsServer.override(settings.naomi.drivingSimSlave == 0);
			config::NetworkServer.override("localhost:" + std::to_string(config::LocalPort));
			config::LocalPort.override(config::LocalPort + settings.naomi.drivingSimSlave);
			if (settings.naomi.drivingSimSlave == 0)
			{
				int x = config::loadInt("window", "left", (1920 - 640) / 2);
				int w = config::loadInt("window", "width", 640);
				std::string region = "config:Dreamcast.Region=" + std::to_string(config::Region);
				for (int i = 0; i < 2; i++)
				{
					std::string slaveNum = "naomi:DrivingSimSlave=" + std::to_string(i + 1);
					std::string left = "window:left=" + std::to_string(i == 1 ? x - w : x + w);
					std::string title = "window:title=\""
							+ (i == 1 ? Ts("Left") : Ts("Right"))
							+ " - " + settings.content.title + '"';
					const char *args[] = {
						"-config", slaveNum.c_str(),
						"-config", region.c_str(),
						"-config", left.c_str(),
						"-config", title.c_str(),
						settings.content.path.c_str()
					};
					os_RunInstance(std::size(args), args);
				}
			}
		}
#endif
	}
	else
	{
		NOTICE_LOG(NAOMI, "NAOMI GAME ID [%s]", settings.content.gameId.c_str());
	}
}

void naomi_cart_ConfigureEEPROM()
{
	if (!settings.platform.isNaomi())
		return;

	RomBootID bootId;
	if (CurrentCartridge->GetBootId(&bootId)
			&& (!memcmp(bootId.boardName, "NAOMI", 5) || !memcmp(bootId.boardName, "Naomi2", 6)))
		configure_naomi_eeprom(&bootId);
	else if (!settings.naomi.slave)
		WARN_LOG(NAOMI, "Can't read ROM boot ID");
}

void naomi_cart_Close()
{
	touchscreen::term();
	printer::term();
	card_reader::term();
	card_reader::barcodeTerm();
	serialModemTerm();
	hopper::term();
	delete CurrentCartridge;
	CurrentCartridge = nullptr;
	NaomiGameInputs = nullptr;
	bios_loaded = false;
	naomi_default_eeprom = nullptr;
}

void naomi_cart_serialize(Serializer& ser)
{
	if (CurrentCartridge != nullptr)
		CurrentCartridge->Serialize(ser);
	touchscreen::serialize(ser);
	printer::serialize(ser);
	hopper::serialize(ser);
}

void naomi_cart_deserialize(Deserializer& deser)
{
	if (CurrentCartridge != nullptr)
		CurrentCartridge->Deserialize(deser);
	touchscreen::deserialize(deser);
	printer::deserialize(deser);
	hopper::deserialize(deser);
}

int naomi_cart_GetPlatform(const char *path)
{
	settings.naomi.multiboard = false;
	const Game *game = FindGame(path);
	if (game == nullptr)
		return DC_PLATFORM_NAOMI;
	else if (game->cart_type == AW)
		return DC_PLATFORM_ATOMISWAVE;
	else if (game->bios != nullptr && !strcmp("naomi2", game->bios))
		return DC_PLATFORM_NAOMI2;
	else if (game->bios != nullptr && !strcmp("segasp", game->bios))
		return DC_PLATFORM_SYSTEMSP;
	else
	{
#ifdef NAOMI_MULTIBOARD
		if (game->multiboard > 0
				&& (!strncmp("f355", game->name, 4) || config::MultiboardSlaves == 2))
			settings.naomi.multiboard = true;
#endif
		return DC_PLATFORM_NAOMI;
	}
}

Cartridge::Cartridge(u32 size)
{
	if (pendingRomMapping.ptr != nullptr && pendingRomMapping.size == size && size != 0)
	{
		RomPtr = pendingRomMapping.ptr;
		RomSize = size;
		romMapped = true;
		if (pendingRomMapping.fill)
			memset(RomPtr, 0xFF, RomSize);
		pendingRomMapping = {};
		return;
	}
	RomPtr = (u8 *)malloc(size);
	if (RomPtr == nullptr)
		throw NaomiCartException(Ts("Memory allocation failed"));
	RomSize = size;
	if (size != 0)
		memset(RomPtr, 0xFF, RomSize);
}

Cartridge::~Cartridge()
{
#ifdef NAOMI_ROM_CACHE
	if (romMapped)
	{
		munmap(RomPtr, RomSize);
		return;
	}
#endif
	if (RomPtr != NULL)
		free(RomPtr);
}

bool Cartridge::Read(u32 offset, u32 size, void* dst)
{
	offset &= 0x1FFFFFFF;
	if (offset >= RomSize || (offset + size) > RomSize)
	{
		static u32 ones = 0xffffffff;

		// Makes Outtrigger boot
		DEBUG_LOG(NAOMI, "Cartridge::Read: overrun: offset %x > rom size %x", offset, RomSize);
		memcpy(dst, &ones, size);
	}
	else
	{
		memcpy(dst, &RomPtr[offset], size);
	}

	return true;
}

bool Cartridge::Write(u32 offset, u32 size, u32 data)
{
	INFO_LOG(NAOMI, "Invalid write @ %08x data %x", offset, data);
	return false;
}

void* Cartridge::GetPtr(u32 offset, u32& size)
{
	offset &= 0x1fffffff;

	if (offset >= RomSize || offset + size > RomSize)
	{
		WARN_LOG(NAOMI, "Invalid naomi cart: offset %x size %x rom size %x", offset, size, RomSize);
		size = 0;
		return nullptr;
	}

	return &RomPtr[offset];
}

bool NaomiCartridge::GetBootId(RomBootID *bootId)
{
	if (RomSize < sizeof(RomBootID))
		return false;
	u8 *p = (u8 *)bootId;
	u32 size = sizeof(RomBootID);
	DmaOffset = 0;
	while (size > 0)
	{
		u32 chunkSize = size;
		void *src = GetDmaPtr(chunkSize);
		if (chunkSize == 0)
			return false;
		memcpy(p, src, chunkSize);
		p += chunkSize;
		size -= chunkSize;
		AdvancePtr(chunkSize);
	}
	return true;
}

void* NaomiCartridge::GetDmaPtr(u32& size)
{
	if ((DmaOffset & 0x1fffffff) >= RomSize)
	{
		INFO_LOG(NAOMI, "Error: DmaOffset (%x) >= RomSize (%x)", DmaOffset, RomSize);
		size = 0;
		return nullptr;
	}
	size = std::min(size, RomSize - (DmaOffset & 0x1fffffff));
	return GetPtr(DmaOffset, size);
}

u32 NaomiCartridge::ReadMem(u32 address, u32 size)
{
//	verify(size != 1); not true anymore with multiboard

	switch (address)
	{
	case NAOMI_DIMM_COMMAND:
		//DEBUG_LOG(NAOMI, "DIMM COMMAND read");
		return 0xffff;
	case NAOMI_DIMM_OFFSETL:
		DEBUG_LOG(NAOMI, "DIMM OFFSETL read");
		return 0xffff;
	case NAOMI_DIMM_PARAMETERL:
		DEBUG_LOG(NAOMI, "DIMM PARAMETERL read");
		return 0xffff;
	case NAOMI_DIMM_PARAMETERH:
		DEBUG_LOG(NAOMI, "DIMM PARAMETERH read");
		return 0xffff;
	case NAOMI_DIMM_STATUS:
		DEBUG_LOG(NAOMI, "DIMM STATUS read");
		return 0x7fff;

	case NAOMI_ROM_OFFSETH_addr:
		return RomPioOffset >> 16 | (RomPioAutoIncrement << 15);

	case NAOMI_ROM_OFFSETL_addr:
		return RomPioOffset & 0xFFFF;

	case NAOMI_ROM_DATA_addr:
		{
			u32 rv = 0;
			Read(RomPioOffset, 2, &rv);
			if (RomPioAutoIncrement)
				RomPioOffset += 2;

			return rv;
		}

	case NAOMI_DMA_COUNT_addr:
		return (u16)DmaCount;

	case NAOMI_BOARDID_READ_addr:
		return NaomiGameIDRead();

	case NAOMI_DMA_OFFSETH_addr:
		return DmaOffset >> 16;
	case NAOMI_DMA_OFFSETL_addr:
		return DmaOffset & 0xFFFF;

	case NAOMI_BOARDID_WRITE_addr:
		return 1;

	default:
		break;
	}

	if (address == NAOMI_MBOARD_DATA_addr || address == NAOMI_MBOARD_OFFSET_addr)
		return 1;
	else {
		DEBUG_LOG(NAOMI, "naomiCart::ReadMem<%d> unknown: %08x", size, address);
		return 0xFFFF;
	}
}

void NaomiCartridge::WriteMem(u32 address, u32 data, u32 size)
{
	switch (address)
	{
	case NAOMI_DIMM_COMMAND:
		 DEBUG_LOG(NAOMI, "DIMM COMMAND Write<%d>: %x", size, data);
		 return;

	case NAOMI_DIMM_OFFSETL:
		DEBUG_LOG(NAOMI, "DIMM OFFSETL Write<%d>: %x", size, data);
		return;
	case NAOMI_DIMM_PARAMETERL:
		DEBUG_LOG(NAOMI, "DIMM PARAMETERL Write<%d>: %x", size, data);
		return;
	case NAOMI_DIMM_PARAMETERH:
		DEBUG_LOG(NAOMI, "DIMM PARAMETERH Write<%d>: %x", size, data);
		return;

	case NAOMI_DIMM_STATUS:
		DEBUG_LOG(NAOMI, "DIMM STATUS Write<%d>: %x", size, data);
		return;

		//These are known to be valid on normal ROMs and DIMM board
	case NAOMI_ROM_OFFSETH_addr:
		RomPioAutoIncrement = (data & 0x8000) != 0;
		RomPioOffset &= 0x0000ffff;
		RomPioOffset |= (data << 16) & 0x7fff0000;
		PioOffsetChanged(RomPioOffset);
		return;

	case NAOMI_ROM_OFFSETL_addr:
		RomPioOffset &= 0xffff0000;
		RomPioOffset |= data;
		PioOffsetChanged(RomPioOffset);
		return;

	case NAOMI_ROM_DATA_addr:
		Write(RomPioOffset, size, data);
		if (RomPioAutoIncrement)
			RomPioOffset += 2;

		return;

	case NAOMI_DMA_OFFSETH_addr:
		DmaOffset &= 0x0000ffff;
		DmaOffset |= (data & 0x7fff) << 16;
		DmaOffsetChanged(DmaOffset);
		return;

	case NAOMI_DMA_OFFSETL_addr:
		DmaOffset &= 0xffff0000;
		DmaOffset |= data;
		DmaOffsetChanged(DmaOffset);
		return;

	case NAOMI_DMA_COUNT_addr:
		DmaCount = data;
		return;

	case NAOMI_BOARDID_WRITE_addr:
		NaomiGameIDWrite((u16)data);
		return;

	case NAOMI_BOARDID_READ_addr:
		return;

	case NAOMI_LED_addr:
		//DEBUG_LOG(NAOMI, "LED %d %d %d %d %d %d %d %d", (data >> 7) & 1, (data >> 6) & 1, (data >> 5) & 1, (data >> 4) & 1,
		//		(data >> 3) & 1, (data >> 2) & 1, (data >> 1) & 1, data & 1);
		return;

	default:
		break;
	}
	if (address != NAOMI_MBOARD_DATA_addr
			&& address != NAOMI_MBOARD_OFFSET_addr
			&& address != NAOMI_MBOARD_STATUS_addr)
		DEBUG_LOG(NAOMI, "naomiCart::WriteMem<%d>: unknown %08x <= %x", size, address, data);
}

void NaomiCartridge::Serialize(Serializer& ser) const
{
	ser << RomPioOffset;
	ser << RomPioAutoIncrement;
	ser << DmaOffset;
	ser << DmaCount;
	Cartridge::Serialize(ser);
}

void NaomiCartridge::Deserialize(Deserializer& deser)
{
	deser >> RomPioOffset;
	deser >> RomPioAutoIncrement;
	deser >> DmaOffset;
	deser >> DmaCount;
	Cartridge::Deserialize(deser);
}

bool M2Cartridge::Read(u32 offset, u32 size, void* dst)
{
	if (offset & 0x40000000)
	{
		if (offset == 0x4001fffe)
		{
			//printf("NAOMI CART DECRYPT read: %08x sz %d\n", offset, size);
			cyptoSetKey(key);
			u16 data = cryptoDecrypt();
			*(u16 *)dst = data;
			return true;
		}
		INFO_LOG(NAOMI, "Invalid read @ %08x", offset);
		return false;
	}
	else if (!(RomPioOffset & 0x20000000))
	{
		// 4MB mode
		offset = (offset & 0x103fffff) | ((offset & 0x07c00000) << 1);
	}
	return NaomiCartridge::Read(offset, size, dst);
}

void* M2Cartridge::GetDmaPtr(u32& size)
{
	if (RomPioOffset & 0x20000000)
		return NaomiCartridge::GetDmaPtr(size);

	// 4MB mode
	u32 offset4mb = (DmaOffset & 0x103fffff) | ((DmaOffset & 0x07c00000) << 1);
	size = std::min(std::min(size, 0x400000 - (offset4mb & 0x3FFFFF)), RomSize - offset4mb);

	return GetPtr(offset4mb, size);
}

bool M2Cartridge::Write(u32 offset, u32 size, u32 data)
{
	if (offset & 0x40000000)
	{
		//printf("NAOMI CART CRYPT write: %08x data %x sz %d\n", offset, data, size);
		if (offset & 0x00020000)
		{
			offset &= sizeof(naomi_cart_ram) - 1;
			naomi_cart_ram[offset] = data;
			naomi_cart_ram[offset + 1] = data >> 8;
			return true;
		}
		switch (offset & 0x1ffff)
		{
			case 0x1fff8:
				cyptoSetLowAddr(data);
				return true;
			case 0x1fffa:
				cyptoSetHighAddr(data);
				return true;
			case 0x1fffc:
				cyptoSetSubkey(data);
				return true;
		}
	}
	return NaomiCartridge::Write(offset, size, data);
}

u16 M2Cartridge::ReadCipheredData(u32 offset)
{
	if ((offset & 0xffff0000) == 0x01000000)
	{
		int base = 2 * (offset & 0x7fff);
		return naomi_cart_ram[base + 1] | (naomi_cart_ram[base] << 8);
	}
	verify(2 * offset + 1 < RomSize);
	return RomPtr[2 * offset + 1] | (RomPtr[2 * offset] << 8);

}

bool M2Cartridge::GetBootId(RomBootID *bootId)
{
	if (RomSize < sizeof(RomBootID))
		return false;
	RomBootID *pBootId = (RomBootID *)RomPtr;
	if ((pBootId->gameTitle[0][0] == '\0'
			|| ((u8)pBootId->gameTitle[0][0] == 0xff && (u8)pBootId->gameTitle[0][1] == 0xff)))
	{
		if (RomSize < 0x800000 + sizeof(RomBootID))
			return false;
		pBootId = (RomBootID *)(RomPtr + 0x800000);
	}
	memcpy(bootId, pBootId, sizeof(RomBootID));

	return true;
}

void M2Cartridge::Serialize(Serializer& ser) const {
	ser << naomi_cart_ram;
	NaomiCartridge::Serialize(ser);
}

void M2Cartridge::Deserialize(Deserializer& deser) {
	deser >> naomi_cart_ram;
	NaomiCartridge::Deserialize(deser);
}
