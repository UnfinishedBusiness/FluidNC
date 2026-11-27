import hashlib
import subprocess
import filecmp, tempfile, shutil, os

# Thank you https://docs.platformio.org/en/latest/projectconf/section_env_build.html !

gitFail = False
try:
    subprocess.check_call(["git", "status"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
except:
    gitFail = True

if gitFail:
    tag = "v4.x.x"
    rev = " (noGit)"
    url = " (noGit)"
else:
    try:
        tag = (
            subprocess.check_output(["git", "describe", "--tags", "--abbrev=0"], stderr=subprocess.DEVNULL)
            .strip()
            .decode("utf-8")
        )
    except:
        tag = "v4.x.x"

    # JC3 fork: ALWAYS carry the BRANCH-COMMIT revision, even on an exact tag. git_info is the
    # firmware's build identity (welcome banner + the $Cap VER token), and the host's firmware-update
    # badge matches the bundle manifest's gitCommit against it as a substring — a tag-only identity
    # would have no hash and read as permanently stale.
    if True:
        branchname = (
            subprocess.check_output(["git", "rev-parse", "--abbrev-ref", "HEAD"])
            .strip()
            .decode("utf-8")
        )
        revision = (
            subprocess.check_output(["git", "rev-parse", "--short", "HEAD"])
            .strip()
            .decode("utf-8")
        )
        # A development image can share HEAD with the last release. Give its
        # actual uncommitted sources an identity the flasher can display.
        changes = subprocess.check_output(["git", "diff", "--no-ext-diff", "--binary", "HEAD"])
        added = subprocess.check_output(["git", "ls-files", "--others", "--exclude-standard", "-z"])
        dirty = ""
        if changes or added:
            digest = hashlib.sha256(changes)
            for name in filter(None, added.split(b"\0")):
                digest.update(name + b"\0")
                digest.update(subprocess.check_output(["git", "hash-object", "--", os.fsdecode(name)]))
            dirty = "-dirty-" + digest.hexdigest()[:10]
        rev = " (%s-%s%s)" % (branchname, revision, dirty)

    try:
        url = (
            subprocess.check_output(["git", "config", "--get", "remote.origin.url"])
            .strip()
            .decode("utf-8")
        )
    except:
        url = "None"

grbl_version = tag.replace('v','').rpartition('.')[0]
git_info = '%s%s' % (tag, rev)
git_url = url

provisional = "FluidNC/src/version.cxx"
final = "FluidNC/src/version.cpp"
with open(provisional, "w") as fp:
    fp.write('const char* grbl_version = \"' + grbl_version + '\";\n')
    fp.write('const char* git_info     = \"' + git_info + '\";\n')
    fp.write('const char* git_url      = \"' + git_url + '\";\n')

if not os.path.exists(final):
    # No version.cpp so rename version.cxx to version.cpp
    os.rename(provisional, final)
elif not filecmp.cmp(provisional, final):
    # version.cxx differs from version.cpp so get rid of the
    # old .cpp and rename .cxx to .cpp
    os.remove(final)
    os.rename(provisional, final)
else:
    # The existing version.cpp is the same as the new version.cxx
    # so we can just leave the old version.cpp in place and get
    # rid of version.cxx
    os.remove(provisional)
